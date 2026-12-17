#include "btk/autoplay/explore.hpp"

#include "btk/core/json_util.hpp"
#include "btk/runtime/control.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <fstream>
#include <future>
#include <limits>
#include <queue>
#include <unordered_set>

namespace btk::autoplay {

namespace {

std::string trafo_ball_kind(const std::string& name) {
    // e.g. P_Trafo_Stone_01 -> Stone
    std::size_t p1 = name.find('_');
    if (p1 == std::string::npos) return {};
    std::size_t p2 = name.find('_', p1 + 1);
    if (p2 == std::string::npos) return {};
    std::size_t p3 = name.find('_', p2 + 1);
    if (p3 == std::string::npos) return name.substr(p2 + 1);
    return name.substr(p2 + 1, p3 - p2 - 1);
}

SteerPoint make_sp(double x, double z) noexcept {
    SteerPoint sp;
    sp.x = x;
    sp.z = z;
    return sp;
}

std::string fmt_sec_name(const char* prefix, int num) {
    char buf[64];
    std::snprintf(buf, sizeof(buf), "%s_%02d", prefix, num);
    return std::string(buf);
}

} // namespace

btk::core::Vec3d node_point(Node node, const Terrain& ground) {
    const auto hs = ground.layers_at(node.i, node.j);
    const double y = (node.k >= 0 && static_cast<std::size_t>(node.k) < hs.size())
        ? hs[static_cast<std::size_t>(node.k)]
        : 0.0;
    return btk::core::Vec3d{cell_centre(node.i), y, cell_centre(node.j)};
}

std::vector<EntityMove> spawn_moves(int sector, btk::core::Vec3d at) {
    std::vector<EntityMove> moves;
    moves.push_back(EntityMove{fmt_sec_name("PR_Resetpoint", sector), at.x, at.y + kExploreSpawnLift, at.z});
    if (sector > 1) {
        moves.push_back(EntityMove{
            fmt_sec_name("PC_TwoFlames", sector - 1),
            at.x, at.y + kExploreSpawnLift - kExploreFlameUnder, at.z});
    }
    return moves;
}

Patches compute_patches(const Terrain& ground) {
    Patches parts;
    parts.of.reserve(ground.total_nodes());
    for (std::size_t col = 0; col < ground.layers.cell_count(); ++col) {
        const Cell c = unpack_cell(ground.layers.cell_keys[col]);
        const auto hs = ground.layers.col_values(col);
        for (std::size_t k = 0; k < hs.size(); ++k) {
            const Node start{c.i, c.j, static_cast<int32_t>(k)};
            const uint64_t sk = pack_node(start);
            if (parts.of.contains(sk)) continue;
            const int pid = static_cast<int>(parts.members.size());
            parts.of.insert_or_assign(sk, pid);
            std::vector<Node> stack{start};
            std::vector<Node> group{start};
            while (!stack.empty()) {
                const Node cur = stack.back();
                stack.pop_back();
                const double h = ground.layers_at(cur.i, cur.j)[static_cast<std::size_t>(cur.k)];
                for (int di = -1; di <= 1; ++di) {
                    for (int dj = -1; dj <= 1; ++dj) {
                        if (di == 0 && dj == 0) continue;
                        const auto nhs = ground.layers_at(cur.i + di, cur.j + dj);
                        for (std::size_t kk = 0; kk < nhs.size(); ++kk) {
                            if (std::abs(nhs[kk] - h) <= kSearchClimb) {
                                const Node n{cur.i + di, cur.j + dj, static_cast<int32_t>(kk)};
                                const uint64_t nk = pack_node(n);
                                if (!parts.of.contains(nk)) {
                                    parts.of.insert_or_assign(nk, pid);
                                    stack.push_back(n);
                                    group.push_back(n);
                                }
                            }
                        }
                    }
                }
            }
            parts.members.push_back(std::move(group));
        }
    }
    return parts;
}

std::string ExploreLink::key() const {
    const char up = lift.has_value() ? '^' : '>';
    return std::to_string(a.i) + "," + std::to_string(a.j) + "," + std::to_string(a.k) +
           up + std::to_string(b.i) + "," + std::to_string(b.j) + "," + std::to_string(b.k);
}

std::vector<ExploreLink> compute_links(
    const Terrain& ground,
    const Patches& parts,
    const std::vector<btk::core::Vec3d>& lifts) {
    std::vector<bool> big(parts.members.size(), false);
    for (std::size_t p = 0; p < parts.members.size(); ++p) {
        big[p] = parts.members[p].size() >= kExploreSmall;
    }

    std::map<std::pair<int, int>, std::pair<double, ExploreLink>> static_links;
    std::map<uint64_t, std::vector<Node>> by_cell;

    for (std::size_t pid = 0; pid < parts.members.size(); ++pid) {
        if (!big[pid]) continue;
        const int pa = static_cast<int>(pid);
        for (const Node& node : parts.members[pid]) {
            by_cell[pack_cell(node.i, node.j)].push_back(node);
            for (const auto& [m, cost] : terrain_neighbours(ground, node)) {
                const auto pb = parts.patch_of(m);
                if (!pb.has_value() || *pb == pa || !big[static_cast<std::size_t>(*pb)]) continue;
                const auto key = std::make_pair(pa, *pb);
                auto it = static_links.find(key);
                if (it == static_links.end() || cost < it->second.first) {
                    static_links[key] = {cost, ExploreLink{node, m, true, std::nullopt}};
                }
            }
        }
    }

    std::vector<Node> border;
    constexpr int kDirs[4][2] = {{1, 0}, {-1, 0}, {0, 1}, {0, -1}};
    for (std::size_t pid = 0; pid < parts.members.size(); ++pid) {
        if (!big[pid]) continue;
        const int pa = static_cast<int>(pid);
        for (const Node& node : parts.members[pid]) {
            bool is_border = false;
            for (const auto& d : kDirs) {
                bool has_same = false;
                const auto it = by_cell.find(pack_cell(node.i + d[0], node.j + d[1]));
                if (it != by_cell.end()) {
                    for (const Node& n : it->second) {
                        if (parts.patch_of(n) == pa) { has_same = true; break; }
                    }
                }
                if (!has_same) { is_border = true; break; }
            }
            if (is_border) border.push_back(node);
        }
    }

    std::map<std::pair<int, int>, std::map<Node, std::pair<double, ExploreLink>>> candidate;
    for (const Node& node : border) {
        const int pa = *parts.patch_of(node);
        const double h = node_point(node, ground).y;
        for (int di = -kExploreFallReach; di <= kExploreFallReach; ++di) {
            for (int dj = -kExploreFallReach; dj <= kExploreFallReach; ++dj) {
                const double d = std::hypot(static_cast<double>(di), static_cast<double>(dj));
                if (d > kExploreFallReach || d < 1.0) continue;
                const auto it = by_cell.find(pack_cell(node.i + di, node.j + dj));
                if (it == by_cell.end()) continue;
                for (const Node& m : it->second) {
                    const int pb = *parts.patch_of(m);
                    if (pb == pa || static_links.contains({pa, pb})) continue;
                    const double dh = node_point(m, ground).y - h;
                    if (dh < -kExploreDrop || dh > kExploreRise) continue;
                    if (d > kExploreReach && dh >= -kExploreFalling) continue;
                    const double score = d + 2.0 * std::max(dh, 0.0);
                    auto& best_map = candidate[{pa, pb}];
                    auto bit = best_map.find(node);
                    if (bit == best_map.end() || score < bit->second.first) {
                        best_map[node] = {score, ExploreLink{node, m, false, std::nullopt}};
                    }
                }
            }
        }
    }

    std::map<std::pair<int, int>, std::pair<double, ExploreLink>> up_links;
    for (const auto& fan : lifts) {
        const auto base = terrain_nearest(ground, fan);
        if (!base.has_value()) continue;
        const auto pa_opt = parts.patch_of(*base);
        if (!pa_opt.has_value() || !big[static_cast<std::size_t>(*pa_opt)]) continue;
        const int pa = *pa_opt;
        const double h = node_point(*base, ground).y;
        const int32_t fi = static_cast<int32_t>(std::floor(fan.x / kCellSize));
        const int32_t fj = static_cast<int32_t>(std::floor(fan.z / kCellSize));
        for (int di = -kExploreLiftReach; di <= kExploreLiftReach; ++di) {
            for (int dj = -kExploreLiftReach; dj <= kExploreLiftReach; ++dj) {
                const double d = std::hypot(static_cast<double>(di), static_cast<double>(dj));
                if (d > kExploreLiftReach) continue;
                const auto it = by_cell.find(pack_cell(fi + di, fj + dj));
                if (it == by_cell.end()) continue;
                for (const Node& m : it->second) {
                    const int pb = *parts.patch_of(m);
                    const double top = node_point(m, ground).y;
                    if (pb == pa || top - h < kExploreLiftRiseLo || top - h > kExploreLiftRiseHi) continue;
                    const auto key = std::make_pair(pa, pb);
                    auto uit = up_links.find(key);
                    if (uit == up_links.end() || d < uit->second.first) {
                        up_links[key] = {d, ExploreLink{*base, m, false, top + 3.0}};
                    }
                }
            }
        }
    }

    std::vector<ExploreLink> result;
    for (const auto& [_, sl] : static_links) result.push_back(sl.second);
    for (const auto& [_, best_map] : candidate) {
        std::vector<std::pair<double, ExploreLink>> ranked;
        ranked.reserve(best_map.size());
        for (const auto& [_, sl] : best_map) ranked.push_back(sl);
        std::sort(ranked.begin(), ranked.end(), [](const auto& a, const auto& b) {
            return a.first < b.first;
        });
        std::vector<ExploreLink> kept;
        for (const auto& [_, link] : ranked) {
            bool far_enough = true;
            for (const auto& k : kept) {
                if (std::hypot(static_cast<double>(link.a.i - k.a.i),
                               static_cast<double>(link.a.j - k.a.j)) < kExploreAlternativeApart) {
                    far_enough = false;
                    break;
                }
            }
            if (far_enough) {
                kept.push_back(link);
                if (static_cast<int>(kept.size()) == kExploreAlternatives) break;
            }
        }
        result.insert(result.end(), kept.begin(), kept.end());
    }
    for (const auto& [_, ul] : up_links) result.push_back(ul.second);
    return result;
}

std::pair<btk::core::Vec3d, btk::core::Vec3d> link_crossing(
    const ExploreLink& link,
    const Terrain& ground,
    double offset) {
    const auto a = node_point(link.a, ground);
    const auto b = node_point(link.b, ground);
    double d = std::hypot(b.x - a.x, b.z - a.z);
    if (d == 0.0) d = 1.0;
    const double lx = -(b.z - a.z) / d * offset;
    const double lz = (b.x - a.x) / d * offset;
    return {
        btk::core::Vec3d{a.x + lx, a.y, a.z + lz},
        btk::core::Vec3d{b.x + lx, b.y, b.z + lz},
    };
}

Explorer::Explorer(
    const Terrain& ground,
    const Patches& parts,
    Runner& runner,
    std::filesystem::path store,
    int workers,
    std::function<void(const std::string&)> log)
    : ground_(ground),
      parts_(parts),
      runner_(runner),
      store_(std::move(store)),
      workers_(std::max(1, workers)),
      log_(std::move(log)),
      clear_(terrain_clearance(ground)) {
    if (std::filesystem::is_regular_file(store_)) {
        std::ifstream in(store_);
        std::string text((std::istreambuf_iterator<char>(in)), std::istreambuf_iterator<char>());
        try {
            auto doc = btk::core::JsonDoc::parse(text);
            if (yyjson_val* root = doc.root(); root && yyjson_is_obj(root)) {
                std::size_t i1, m1;
                yyjson_val *k1, *v1;
                yyjson_obj_foreach(root, i1, m1, k1, v1) {
                    if (!yyjson_is_obj(v1)) continue;
                    std::string lk(yyjson_get_str(k1), yyjson_get_len(k1));
                    std::size_t i2, m2;
                    yyjson_val *k2, *v2;
                    yyjson_obj_foreach(v1, i2, m2, k2, v2) {
                        if (!yyjson_is_obj(v2)) continue;
                        std::string bk(yyjson_get_str(k2), yyjson_get_len(k2));
                        ExploreTrial tr;
                        tr.held = btk::core::json_bool(v2, "held").value_or(false);
                        tr.rush = btk::core::json_bool(v2, "rush").value_or(false);
                        tr.note = std::string(btk::core::json_str(v2, "note").value_or(""));
                        tr.offset = btk::core::json_num(v2, "offset").value_or(0.0);
                        trials_[lk][bk] = std::move(tr);
                    }
                }
            }
        } catch (...) {
        }
    }
}

void Explorer::save() const {
    btk::core::JsonMutDoc doc;
    yyjson_mut_val* root = yyjson_mut_obj(doc.get());
    yyjson_mut_doc_set_root(doc.get(), root);
    for (const auto& [lk, by_ball] : trials_) {
        yyjson_mut_val* obj = yyjson_mut_obj(doc.get());
        for (const auto& [bk, tr] : by_ball) {
            yyjson_mut_val* to = yyjson_mut_obj(doc.get());
            yyjson_mut_obj_add_bool(doc.get(), to, "held", tr.held);
            yyjson_mut_obj_add_bool(doc.get(), to, "rush", tr.rush);
            yyjson_mut_obj_add_strcpy(doc.get(), to, "note", tr.note.c_str());
            yyjson_mut_obj_add_real(doc.get(), to, "offset", tr.offset);
            yyjson_mut_obj_add(obj, yyjson_mut_strcpy(doc.get(), bk.c_str()), to);
        }
        yyjson_mut_obj_add(root, yyjson_mut_strcpy(doc.get(), lk.c_str()), obj);
    }
    std::ofstream out(store_);
    out << doc.dump(true);
}

void Explorer::follow(
    const std::vector<SteerPoint>& points,
    Node end,
    std::string ball,
    std::string start_ball) {
    if (points.empty()) {
        lead_.reset();
        return;
    }
    lead_ = points;
    lead_end_ = end;
    lead_ball_ = std::move(ball);
    lead_start_ = std::move(start_ball);
}

std::optional<ExploreTrial> Explorer::known(
    const ExploreLink& link, std::string_view ball, int sector) const {
    if (link.is_static) return ExploreTrial{true, false, "static", 0.0};
    auto it = trials_.find(link.key());
    if (it == trials_.end()) return std::nullopt;
    auto it2 = it->second.find(std::string(ball) + "@" + std::to_string(sector));
    if (it2 == it->second.end()) return std::nullopt;
    return it2->second;
}

Node Explorer::spawn_for(const ExploreLink& link) const {
    const auto a = node_point(link.a, ground_);
    const auto b = node_point(link.b, ground_);
    double len = std::hypot(b.x - a.x, b.z - a.z);
    if (len == 0.0) len = 1.0;
    const double ux = (a.x - b.x) / len;
    const double uz = (a.z - b.z) / len;
    const int pa = *parts_.patch_of(link.a);
    Node best = link.a;
    for (int step = 1; step <= kExploreRunUp; ++step) {
        const int32_t i = static_cast<int32_t>(std::floor(a.x + ux * step));
        const int32_t j = static_cast<int32_t>(std::floor(a.z + uz * step));
        const auto hs = ground_.layers_at(i, j);
        std::optional<Node> found;
        for (std::size_t k = 0; k < hs.size(); ++k) {
            const Node cand{i, j, static_cast<int32_t>(k)};
            if (parts_.patch_of(cand) == pa) {
                found = cand;
                break;
            }
        }
        if (!found.has_value()) break;
        best = *found;
    }
    return best;
}

bool Explorer::try_link(
    const ExploreLink& link, std::string_view ball, int sector, bool rush, double offset) {
    const auto s = node_point(spawn_for(link), ground_);
    const auto [a, b] = link_crossing(link, ground_, offset);
    double d = std::hypot(b.x - a.x, b.z - a.z);
    if (d == 0.0) d = 1.0;
    const double past_x = b.x + (b.x - a.x) / d * 3.0;
    const double past_z = b.z + (b.z - a.z) / d * 3.0;

    SteerPoint sp_a;
    sp_a.x = a.x; sp_a.z = a.z; sp_a.y = link.lift;
    sp_a.hold = (rush && !link.lift.has_value()) ? -1 : 0;
    SteerPoint sp_b;
    sp_b.x = b.x; sp_b.z = b.z;
    sp_b.hold = rush ? -1 : 0;
    std::vector<SteerPoint> points = {
        make_sp(s.x, s.z),
        sp_a,
        sp_b,
        make_sp(past_x, past_z),
    };
    auto moves = spawn_moves(sector, s);
    const double rise = link.lift.has_value() ? (*link.lift - a.y) : 0.0;
    int frames = btk::runtime::steer_from(sector) + 120 +
                 static_cast<int>((btk::core::v_dist(s, a) + d + 3.0 * rise) / 0.15) + 240;
    std::string start_ball(ball);
    if (lead_.has_value()) {
        if (ball != lead_ball_) return false;
        const auto path = terrain_find_path(ground_, clear_, *lead_end_, spawn_for(link));
        std::vector<SteerPoint> combined = *lead_;
        if (path.has_value() && path->size() > 1) {
            auto walk = simplify_steer(*path);
            if (walk.size() > 1) combined.insert(combined.end(), walk.begin() + 1, walk.end());
        }
        combined.insert(combined.end(), points.begin() + 1, points.end());
        points = std::move(combined);
        moves.clear();
        frames = btk::runtime::steer_from(sector) + static_cast<int>(steer_path_length(points) / 0.12) + 600;
        start_ball = lead_start_;
    }

    const auto out = runner_.run(points, sector, start_ball, frames, std::nullopt, moves);
    bool arrived = false;
    for (const auto& r : out.trace) {
        if (std::hypot(r.where.x - b.x, r.where.z - b.z) < kExploreArrive &&
            r.where.y - b.y >= kExploreHeightLo && r.where.y - b.y <= kExploreHeightHi) {
            arrived = true;
            break;
        }
    }
    if (!arrived) return false;
    for (const auto& f : out.falls) {
        if (f.frame >= out.start) return false;
    }
    if (out.trace.empty()) return false;
    const auto last = out.trace.back().where;
    return std::hypot(last.x - b.x, last.z - b.z) < 8.0 && std::abs(last.y - b.y) < 5.0;
}

ExploreTrial Explorer::trial(const ExploreLink& link, std::string_view ball, int sector) {
    for (double offset : {0.0, 1.5, -1.5}) {
        for (bool rush : {false, true}) {
            if (try_link(link, ball, sector, rush, offset)) {
                return ExploreTrial{true, rush, {}, offset};
            }
        }
    }
    return ExploreTrial{false, false, {}, 0.0};
}

void Explorer::try_all(const std::vector<std::pair<ExploreLink, std::string>>& wanted_in, int sector) {
    std::vector<std::pair<ExploreLink, std::string>> wanted;
    for (const auto& [link, b] : wanted_in) {
        if (!known(link, b, sector).has_value()) wanted.emplace_back(link, b);
    }
    if (wanted.empty()) return;
    if (log_) log_("  trying " + std::to_string(wanted.size()) + " links");

    std::vector<ExploreTrial> results(wanted.size());
    std::size_t idx = 0;
    while (idx < wanted.size()) {
        const std::size_t batch = std::min(static_cast<std::size_t>(workers_), wanted.size() - idx);
        std::vector<std::future<ExploreTrial>> futs;
        futs.reserve(batch);
        for (std::size_t k = 0; k < batch; ++k) {
            futs.push_back(std::async(std::launch::async, [&, pos = idx + k]() {
                return trial(wanted[pos].first, wanted[pos].second, sector);
            }));
        }
        for (std::size_t k = 0; k < batch; ++k) {
            results[idx + k] = futs[k].get();
        }
        idx += batch;
    }

    for (std::size_t i = 0; i < wanted.size(); ++i) {
        const auto& [link, ball] = wanted[i];
        const auto& res = results[i];
        trials_[link.key()][ball + "@" + std::to_string(sector)] = res;
        if (log_) {
            const auto a = node_point(link.a, ground_);
            const auto b = node_point(link.b, ground_);
            char buf[256];
            std::snprintf(buf, sizeof(buf),
                "    %-5s (%.0f,%.0f,%.0f) %s (%.0f,%.0f,%.0f): %s",
                ball.c_str(), a.x, a.y, a.z,
                link.lift.has_value() ? "up" : "->",
                b.x, b.y, b.z,
                res.held ? (res.rush ? "holds with a run" : "holds") : "fails");
            log_(std::string(buf));
        }
    }
    save();
}

std::optional<ExploreWay> find_explore_way(
    Explorer& explorer,
    const std::vector<ExploreLink>& all_links,
    Node start,
    Node goal,
    std::string_view ball,
    const std::map<std::string, Node>& trafos,
    int sector,
    int rounds,
    const std::set<std::pair<std::string, std::string>>& banned,
    const std::optional<std::string>& want_ball) {
    const auto& ground = explorer.ground();
    const auto& parts = explorer.parts();
    std::map<int, std::vector<const ExploreLink*>> by_patch_out;
    for (const auto& link : all_links) {
        if (auto pa = parts.patch_of(link.a); pa.has_value()) {
            by_patch_out[*pa].push_back(&link);
        }
    }
    std::map<int, std::vector<std::pair<std::string, Node>>> trafo_at;
    for (const auto& [name, node] : trafos) {
        if (auto p = parts.patch_of(node); p.has_value()) {
            trafo_at[*p].emplace_back(trafo_ball_kind(name), node);
        }
    }
    const auto goal_patch = parts.patch_of(goal);
    if (!goal_patch.has_value()) return std::nullopt;

    using StateKey = std::pair<Node, std::string>;
    struct BackEntry {
        Node prev_node{};
        std::string prev_ball;
        bool is_link = false;
        const ExploreLink* link = nullptr;
        Node trafo_node{};
    };
    struct QItem {
        double cost = 0.0;
        Node node{};
        std::string ball;
        bool operator>(const QItem& o) const noexcept { return cost > o.cost; }
    };

    for (int round = 0; round < rounds; ++round) {
        std::map<StateKey, double> best;
        std::map<StateKey, BackEntry> back;
        std::priority_queue<QItem, std::vector<QItem>, std::greater<QItem>> pq;
        const StateKey start_key{start, std::string(ball)};
        best[start_key] = 0.0;
        pq.push(QItem{0.0, start, std::string(ball)});

        std::optional<std::tuple<double, Node, std::string>> found;
        while (!pq.empty()) {
            const auto cur = pq.top();
            pq.pop();
            const StateKey sk{cur.node, cur.ball};
            if (cur.cost > best[sk]) continue;
            const auto pa = parts.patch_of(cur.node);
            if (!pa.has_value()) continue;
            const auto here = node_point(cur.node, ground);
            if (*pa == *goal_patch && (!want_ball.has_value() || cur.ball == *want_ball)) {
                const double total = cur.cost + btk::core::v_dist(here, node_point(goal, ground));
                if (!found.has_value() || total < std::get<0>(*found)) {
                    found = {total, cur.node, cur.ball};
                }
                continue;
            }
            if (auto it = by_patch_out.find(*pa); it != by_patch_out.end()) {
                for (const ExploreLink* link : it->second) {
                    if (banned.contains({link->key(), cur.ball})) continue;
                    const auto tr = explorer.known(*link, cur.ball, sector);
                    if (tr.has_value() && !tr->held) continue;
                    const auto a = node_point(link->a, ground);
                    const auto e = node_point(link->b, ground);
                    const double step = btk::core::v_dist(here, a) + btk::core::v_dist(a, e) +
                                        (link->is_static ? 0.0 : kExploreLinkCost);
                    const double total = cur.cost + step;
                    const StateKey nk{link->b, cur.ball};
                    auto bit = best.find(nk);
                    if (bit == best.end() || total < bit->second) {
                        best[nk] = total;
                        back[nk] = BackEntry{cur.node, cur.ball, true, link, {}};
                        pq.push(QItem{total, link->b, cur.ball});
                    }
                }
            }
            if (auto it = trafo_at.find(*pa); it != trafo_at.end()) {
                for (const auto& [kind, tnode] : it->second) {
                    if (kind == cur.ball) continue;
                    const double step = btk::core::v_dist(here, node_point(tnode, ground)) + kExploreSwitchCost;
                    const double total = cur.cost + step;
                    const StateKey nk{tnode, kind};
                    auto bit = best.find(nk);
                    if (bit == best.end() || total < bit->second) {
                        best[nk] = total;
                        back[nk] = BackEntry{cur.node, cur.ball, false, nullptr, tnode};
                        pq.push(QItem{total, tnode, kind});
                    }
                }
            }
        }
        if (!found.has_value()) return std::nullopt;

        std::vector<ExploreStep> steps;
        StateKey st{std::get<1>(*found), std::get<2>(*found)};
        for (auto bit = back.find(st); bit != back.end(); bit = back.find(st)) {
            const auto& be = bit->second;
            if (be.is_link) {
                const auto tr = explorer.known(*be.link, be.prev_ball, sector);
                steps.push_back(ExploreStep{
                    "link", be.link->a, be.link->b, be.prev_ball,
                    tr.has_value() && tr->rush, *be.link, tr.has_value() ? tr->offset : 0.0});
            } else {
                steps.push_back(ExploreStep{"trafo", be.prev_node, be.trafo_node, st.second, false, std::nullopt, 0.0});
            }
            st = {be.prev_node, be.prev_ball};
        }
        std::reverse(steps.begin(), steps.end());

        std::vector<std::pair<ExploreLink, std::string>> untried;
        for (const auto& s : steps) {
            if (s.kind == "link" && s.link.has_value() && !explorer.known(*s.link, s.ball, sector).has_value()) {
                untried.emplace_back(*s.link, s.ball);
            }
        }
        if (untried.empty()) {
            return ExploreWay{std::move(steps), std::get<0>(*found)};
        }
        explorer.try_all(untried, sector);
    }
    return std::nullopt;
}

std::vector<SteerPoint> route_explore_way(
    const Explorer& explorer,
    const ExploreWay& way,
    Node start,
    Node goal,
    const std::map<std::string, Node>& trafos,
    std::string_view initial_ball) {
    const auto& ground = explorer.ground();
    const auto& clear = explorer.clearance();
    std::map<std::string, btk::core::Vec3d> trafo_points;
    for (const auto& [name, n] : trafos) trafo_points[name] = node_point(n, ground);

    std::vector<SteerPoint> points;
    Node at = start;
    std::string cur_ball(initial_ball);

    auto walk = [&](Node a, Node b, const std::optional<std::string>& keep_ball, const std::optional<Node>& aim) {
        std::vector<btk::core::Vec3d> avoid;
        for (const auto& [name, n] : trafos) {
            if (aim.has_value() && n == *aim) continue;
            if (keep_ball.has_value() && trafo_ball_kind(name) == *keep_ball) continue;
            avoid.push_back(trafo_points[name]);
        }
        const auto pa = node_point(a, ground);
        const auto pb = node_point(b, ground);
        std::unordered_set<uint64_t> blocked_cells;
        for (const auto& av : avoid) {
            if (std::hypot(pa.x - av.x, pa.z - av.z) < kExploreTrafoClear + 1.0 ||
                std::hypot(pb.x - av.x, pb.z - av.z) < kExploreTrafoClear + 1.0) {
                continue;
            }
            const int r = static_cast<int>(std::ceil(kExploreTrafoClear / kCellSize));
            const int32_t ci0 = static_cast<int32_t>(std::floor(av.x / kCellSize));
            const int32_t cj0 = static_cast<int32_t>(std::floor(av.z / kCellSize));
            for (int di = -r - 1; di <= r + 1; ++di) {
                for (int dj = -r - 1; dj <= r + 1; ++dj) {
                    if (std::hypot(cell_centre(ci0 + di) - av.x, cell_centre(cj0 + dj) - av.z) < kExploreTrafoClear) {
                        blocked_cells.insert(pack_cell(ci0 + di, cj0 + dj));
                    }
                }
            }
        }

        // Run A* on ground, skipping blocked_cells if any
        std::optional<std::vector<btk::core::Vec3d>> path;
        if (blocked_cells.empty()) {
            path = terrain_find_path(ground, clear, a, b);
        } else {
            Terrain filtered;
            filtered.spans = ground.spans;
            filtered.layers.reserve(ground.layers.cell_count(), ground.layers.value_count());
            for (std::size_t col = 0; col < ground.layers.cell_count(); ++col) {
                const uint64_t ck = ground.layers.cell_keys[col];
                if (blocked_cells.contains(ck)) continue;
                filtered.layers.push_cell(ck, ground.layers.col_values(col));
            }
            path = terrain_find_path(filtered, clear, a, b);
        }

        std::vector<SteerPoint> found;
        if (!path.has_value()) {
            found.push_back(make_sp(pa.x, pa.z));
            found.push_back(make_sp(pb.x, pb.z));
        } else {
            found = simplify_steer(*path);
        }
        if (points.empty()) {
            points.insert(points.end(), found.begin(), found.end());
        } else if (found.size() > 1) {
            points.insert(points.end(), found.begin() + 1, found.end());
        }
    };

    for (const auto& st : way.steps) {
        if (st.kind == "trafo") {
            walk(at, st.b, cur_ball, st.b);
            at = st.b;
            cur_ball = st.ball;
            continue;
        }
        walk(at, st.a, st.ball, std::nullopt);
        const auto [pa, pb] = link_crossing(*st.link, ground, st.offset);
        if (st.link->lift.has_value() || st.offset != 0.0 || st.rush) {
            SteerPoint sp;
            sp.x = pa.x; sp.z = pa.z; sp.y = st.link->lift;
            sp.hold = (st.rush && !st.link->lift.has_value()) ? -1 : 0;
            points.push_back(sp);
        }
        SteerPoint sp_end;
        sp_end.x = pb.x; sp_end.z = pb.z;
        sp_end.hold = st.rush ? -1 : 0;
        points.push_back(sp_end);
        at = st.b;
        cur_ball = st.ball;
    }
    walk(at, goal, cur_ball, std::nullopt);
    return points;
}

} // namespace btk::autoplay
