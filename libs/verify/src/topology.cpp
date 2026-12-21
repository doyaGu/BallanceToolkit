#include "btk/verify/topology.hpp"

#include "btk/core/json_util.hpp"

#include <algorithm>
#include <cmath>
#include <deque>
#include <limits>
#include <map>
#include <queue>
#include <set>
#include <stdexcept>
#include <tuple>
#include <unordered_map>

namespace btk::verify {
namespace {

using btk::autoplay::Ways;
using btk::autoplay::kBallsLex;
using btk::core::Vec3d;

int ball_index(std::string_view ball) {
    const int b = btk::autoplay::ball_to_lex(ball);
    if (b < 0) throw std::invalid_argument("unknown ball: " + std::string(ball));
    return b;
}

std::optional<uint32_t> nearest_nid(const Ways& ways, Vec3d pos, double max_xz = 5.0, double max_y = 4.5) {
    uint32_t best = UINT32_MAX;
    double best_d = 1e30;
    for (uint32_t nid = 0; nid < ways.num_nodes(); ++nid) {
        const auto& p = ways.places[nid];
        const double dx = p.x - pos.x, dz = p.z - pos.z;
        const double dy = std::abs(p.y - pos.y);
        const double xz = std::hypot(dx, dz);
        if (xz > max_xz || dy > max_y) continue;
        const double d = xz * xz + 2.0 * dy * dy;
        if (d < best_d) {
            best_d = d;
            best = nid;
        }
    }
    if (best == UINT32_MAX) return std::nullopt;
    return best;
}

std::vector<TopologyMarker> extract_markers(const std::vector<extract::SceneObject>& scene) {
    std::vector<TopologyMarker> out;
    std::vector<std::pair<int, TopologyMarker>> checkpoints;
    for (const auto& obj : scene) {
        if (obj.has_group("PS_Levelstart") || obj.name.starts_with("PS_FourFlames")) {
            out.push_back({obj.name, "start", obj.at, 1});
        } else if (obj.has_group("PE_Levelende") || obj.name.starts_with("PE_Balloon")) {
            out.push_back({obj.name, "finish", obj.at, 0});
        } else if (obj.has_group("PC_Checkpoints") || obj.name.starts_with("PC_TwoFlames")) {
            int sec = 2;
            const auto pos = obj.name.rfind('_');
            if (pos != std::string::npos && pos + 1 < obj.name.size()) {
                try { sec = std::stoi(obj.name.substr(pos + 1)) + 1; } catch (...) {}
            }
            checkpoints.push_back({sec, {obj.name, "checkpoint", obj.at, sec}});
        }
    }
    std::sort(checkpoints.begin(), checkpoints.end(),
              [](const auto& a, const auto& b) { return a.first < b.first; });
    for (auto& [_, m] : checkpoints) out.push_back(std::move(m));
    const int final_sec = checkpoints.empty() ? 1 : checkpoints.back().first;
    for (auto& m : out) {
        if (m.kind == "finish") m.sector = final_sec;
    }
    return out;
}

std::map<std::string, Vec3d> extract_trafos(const std::vector<extract::SceneObject>& scene) {
    std::map<std::string, Vec3d> out;
    for (const auto& obj : scene) {
        if (obj.name.starts_with("P_Trafo_Wood") || obj.name.starts_with("P_Trafo_Stone") ||
            obj.name.starts_with("P_Trafo_Paper") || obj.has_group("P_Trafo_Wood") ||
            obj.has_group("P_Trafo_Stone") || obj.has_group("P_Trafo_Paper")) {
            out.emplace(obj.name, obj.at);
        }
    }
    return out;
}

std::vector<autoplay::FanField> extract_fans(const std::vector<extract::SceneObject>& scene) {
    std::vector<autoplay::FanField> out;
    for (const auto& obj : scene) {
        if (obj.name.starts_with("P_Modul_18") || obj.has_group("P_Modul_18")) {
            // Retail P_Modul_18 updraft column spans ~5x5 XZ and rises ~18u above base.
            autoplay::FanField f;
            f.low = {obj.at.x - 2.5, obj.at.y, obj.at.z - 2.5};
            f.high = {obj.at.x + 2.5, obj.at.y + 18.0, obj.at.z + 2.5};
            out.push_back(std::move(f));
        }
    }
    return out;
}

// Compute BFS distance array on a directed adjacency list.
std::vector<int> bfs_dist(std::size_t n, const std::vector<std::vector<uint32_t>>& adj,
                          const std::vector<uint32_t>& seeds) {
    std::vector<int> dist(n, -1);
    std::deque<uint32_t> q;
    for (uint32_t s : seeds) {
        if (s < n && dist[s] < 0) {
            dist[s] = 0;
            q.push_back(s);
        }
    }
    while (!q.empty()) {
        const uint32_t u = q.front();
        q.pop_front();
        const int nd = dist[u] + 1;
        for (uint32_t v : adj[u]) {
            if (dist[v] < 0) {
                dist[v] = nd;
                q.push_back(v);
            }
        }
    }
    return dist;
}

void add_vec3(yyjson_mut_doc* d, yyjson_mut_val* obj, const char* key, Vec3d v) {
    auto* a = yyjson_mut_obj_add_arr(d, obj, key);
    for (double x : {v.x, v.y, v.z}) yyjson_mut_arr_add_real(d, a, x);
}

} // namespace

std::string TopologyReport::to_json(bool pretty) const {
    core::JsonMutDoc doc;
    auto* d = doc.get();
    auto* root = yyjson_mut_obj(d);
    yyjson_mut_doc_set_root(d, root);
    yyjson_mut_obj_add_strcpy(d, root, "status", status.c_str());
    yyjson_mut_obj_add_int(d, root, "nodes", nodes);
    yyjson_mut_obj_add_int(d, root, "reachable_states", reachable_states);
    yyjson_mut_obj_add_int(d, root, "coreachable_states", coreachable_states);
    yyjson_mut_obj_add_bool(d, root, "finish_reachable", finish_reachable);

    auto* space = yyjson_mut_obj_add_obj(d, root, "spatial_layers");
    yyjson_mut_obj_add_int(d, space, "columns", columns);
    yyjson_mut_obj_add_int(d, space, "stacked_columns", stacked_columns);
    yyjson_mut_obj_add_int(d, space, "multi_layer_columns", multi_layer_columns);
    yyjson_mut_obj_add_int(d, space, "max_layers", max_layers);

    auto* tarr = yyjson_mut_obj_add_arr(d, root, "traps");
    for (const auto& t : traps) {
        auto* o = yyjson_mut_arr_add_obj(d, tarr);
        yyjson_mut_obj_add_strcpy(d, o, "kind", t.kind.c_str());
        yyjson_mut_obj_add_strcpy(d, o, "ball", t.ball.c_str());
        yyjson_mut_obj_add_int(d, o, "node_count", t.node_count);
        add_vec3(d, o, "centroid", t.centroid);
        add_vec3(d, o, "sample", t.sample);
        if (!t.detail.empty()) yyjson_mut_obj_add_strcpy(d, o, "detail", t.detail.c_str());
    }

    auto* barr = yyjson_mut_obj_add_arr(d, root, "branches");
    for (const auto& b : branches) {
        auto* o = yyjson_mut_arr_add_obj(d, barr);
        yyjson_mut_obj_add_strcpy(d, o, "id", b.id.c_str());
        yyjson_mut_obj_add_strcpy(d, o, "status", b.status.c_str());
        yyjson_mut_obj_add_bool(d, o, "reachable_from_start", b.reachable_from_start);
        yyjson_mut_obj_add_bool(d, o, "reaches_finish", b.reaches_finish);
        yyjson_mut_obj_add_int(d, o, "waypoints_reached", b.waypoints_reached);
        yyjson_mut_obj_add_int(d, o, "total_waypoints", b.total_waypoints);
        if (!b.reason.empty()) yyjson_mut_obj_add_strcpy(d, o, "reason", b.reason.c_str());
    }

    auto* sarr = yyjson_mut_obj_add_arr(d, root, "drop_shortcuts");
    for (const auto& s : drop_shortcuts) {
        auto* o = yyjson_mut_arr_add_obj(d, sarr);
        add_vec3(d, o, "from", s.from);
        add_vec3(d, o, "to", s.to);
        yyjson_mut_obj_add_strcpy(d, o, "ball", s.ball.c_str());
        yyjson_mut_obj_add_real(d, o, "drop", s.drop);
        yyjson_mut_obj_add_real(d, o, "horizontal_span", s.horizontal_span);
        yyjson_mut_obj_add_int(d, o, "rolling_detour_steps", s.rolling_detour_steps);
        yyjson_mut_obj_add_bool(d, o, "skips_checkpoint", s.skips_checkpoint);
        if (s.skips_checkpoint) yyjson_mut_obj_add_int(d, o, "skipped_sector", s.skipped_sector);
    }

    auto* farr = yyjson_mut_obj_add_arr(d, root, "findings");
    for (const auto& f : findings) yyjson_mut_arr_add_strcpy(d, farr, f.c_str());
    return doc.dump(pretty);
}

TopologyReport analyze_topology(
    const std::vector<extract::SceneObject>& scene,
    const TopologyOptions& opts) {
    if (opts.cell_size < 1.0 || opts.layer_separation <= 0.0)
        throw std::invalid_argument("invalid topology cell_size or layer_separation");

    const int start_bidx = ball_index(opts.start_ball);
    std::vector<int> finish_bidxs;
    for (const auto& b : opts.finish_balls) finish_bidxs.push_back(ball_index(b));
    if (finish_bidxs.empty()) throw std::invalid_argument("finish_balls cannot be empty");

    const auto markers = opts.markers.empty() ? extract_markers(scene) : opts.markers;
    const auto trafos = opts.trafos.empty() ? extract_trafos(scene) : opts.trafos;
    const auto fans = opts.fans.empty() ? extract_fans(scene) : opts.fans;

    auto ground = autoplay::build_ground(scene, opts.parts);
    auto ways = Ways::build(ground, fans, trafos);

    TopologyReport rep;
    const std::size_t n_nodes = ways.num_nodes();
    rep.nodes = static_cast<int>(n_nodes);

    // 1. Stacked spatial layer geometry over Phys_Floors navigation nodes.
    std::map<std::pair<int, int>, std::vector<double>> col_ys;
    for (uint32_t nid = 0; nid < n_nodes; ++nid) {
        const auto& p = ways.places[nid];
        const int cx = static_cast<int>(std::floor(p.x / opts.cell_size));
        const int cz = static_cast<int>(std::floor(p.z / opts.cell_size));
        col_ys[{cx, cz}].push_back(p.y);
    }
    rep.columns = static_cast<int>(col_ys.size());
    for (auto& [_, ys] : col_ys) {
        std::sort(ys.begin(), ys.end());
        int layers = 0;
        double last_y = -1e30;
        for (double y : ys) {
            if (layers == 0 || y - last_y >= opts.layer_separation) {
                ++layers;
                last_y = y;
            }
        }
        rep.max_layers = std::max(rep.max_layers, layers);
        if (layers >= 2) ++rep.stacked_columns;
        if (layers >= 3) ++rep.multi_layer_columns;
    }

    if (n_nodes == 0) {
        rep.status = "failed";
        rep.findings.push_back("no navigable floor nodes found");
        return rep;
    }

    // 2. Build forward & backward 3N state adjacency lists from Ways::ensure_state_csr().
    const auto& csr = ways.ensure_state_csr();
    const std::size_t n_states = n_nodes * 3;
    std::vector<std::vector<uint32_t>> fwd(n_states), bwd(n_states);
    std::vector<std::vector<uint32_t>> roll_fwd(n_states); // non-drop rolling/climb/lift edges for detour check

    for (uint32_t v = 0; v < n_states; ++v) {
        const uint32_t beg = csr.graph.indptr[v];
        const uint32_t end = csr.graph.indptr[v + 1];
        const uint32_t v_nid = v / 3;
        for (uint32_t ei = beg; ei < end; ++ei) {
            const uint32_t u = csr.graph.indices[ei];
            const uint32_t u_nid = u / 3;
            bwd[v].push_back(u);
            fwd[u].push_back(v);
            const auto tag = ways.kinds[csr.edge_kind[ei]].tag;
            const bool is_drop = (tag == autoplay::StepTag::Flight || tag == autoplay::StepTag::Fall) &&
                                 (ways.places[u_nid].y - ways.places[v_nid].y >= opts.min_shortcut_drop);
            if (!is_drop) {
                roll_fwd[u].push_back(v);
            }
        }
    }

    // Locate start, checkpoints, and finish markers.
    std::optional<TopologyMarker> start_m, finish_m;
    std::vector<TopologyMarker> checkpoints;
    for (const auto& m : markers) {
        if (m.kind == "start" && !start_m) start_m = m;
        else if (m.kind == "finish" && !finish_m) finish_m = m;
        else if (m.kind == "checkpoint") checkpoints.push_back(m);
    }
    if (!start_m || !finish_m) {
        rep.status = "failed";
        rep.findings.push_back("missing start or finish marker for topology analysis");
        return rep;
    }

    const auto start_nid = nearest_nid(ways, start_m->position, 10.0, 6.0);
    // Match autoplay::Guide::Guide() goal snapping (reach 30) for PE_Balloon docking bridges.
    std::optional<uint32_t> finish_nid = nearest_nid(ways, finish_m->position, 12.0, 6.0);
    if (!finish_nid) {
        if (auto gn = autoplay::nearest_node(ways.ground, finish_m->position, 30)) {
            finish_nid = ways.find_nid(*gn);
        }
    }
    if (!start_nid || !finish_nid) {
        rep.status = "failed";
        if (!start_nid) rep.findings.push_back("start marker is disconnected from navigable floor");
        if (!finish_nid) rep.findings.push_back("finish marker is disconnected from navigable floor");
        return rep;
    }

    const uint32_t start_state = (*start_nid) * 3u + static_cast<uint32_t>(start_bidx);
    std::vector<uint32_t> finish_states;
    for (int fb : finish_bidxs) {
        finish_states.push_back((*finish_nid) * 3u + static_cast<uint32_t>(fb));
    }

    const auto fwd_dist = bfs_dist(n_states, fwd, {start_state});
    const auto bwd_dist = bfs_dist(n_states, bwd, finish_states);

    for (std::size_t s = 0; s < n_states; ++s) {
        if (fwd_dist[s] >= 0) ++rep.reachable_states;
        if (bwd_dist[s] >= 0) ++rep.coreachable_states;
    }
    rep.finish_reachable = (bwd_dist[start_state] >= 0);
    if (!rep.finish_reachable) {
        rep.status = "failed";
        rep.findings.push_back("finish is not reachable from start with allowed finish balls");
    }

    // 3. Check each checkpoint for checkpoint softlock (cannot reach finish from checkpoint).
    std::vector<std::pair<int, uint32_t>> cp_nids;
    for (const auto& cp : checkpoints) {
        const auto cnid = nearest_nid(ways, cp.position, 6.0, 5.0);
        if (!cnid) {
            rep.status = "failed";
            rep.findings.push_back("checkpoint " + cp.id + " is disconnected from navigable floor");
            continue;
        }
        cp_nids.emplace_back(cp.sector, *cnid);
        bool reached = false, can_finish = false;
        for (int b = 0; b < 3; ++b) {
            const uint32_t st = (*cnid) * 3u + static_cast<uint32_t>(b);
            if (fwd_dist[st] >= 0) {
                reached = true;
                if (bwd_dist[st] >= 0) can_finish = true;
            }
        }
        if (reached && !can_finish) {
            rep.status = "failed";
            TopologyTrap tr;
            tr.kind = "checkpoint_softlock";
            tr.ball = "any";
            tr.node_count = 1;
            tr.centroid = cp.position;
            tr.sample = ways.places[*cnid];
            tr.detail = "checkpoint " + cp.id + " cannot reach finish";
            rep.traps.push_back(std::move(tr));
            rep.findings.push_back("checkpoint softlock at " + cp.id);
        }
    }

    // 4. Cluster geometric softlocks: reachable states that cannot reach finish.
    // Separate by ball index and spatial proximity.
    std::vector<uint8_t> is_trapped(n_states, 0);
    for (std::size_t s = 0; s < n_states; ++s) {
        if (fwd_dist[s] >= 0 && bwd_dist[s] < 0) is_trapped[s] = 1;
    }
    // Build fast undirected spatial neighbor list on nodes for clustering trapped regions.
    std::vector<uint8_t> visited(n_states, 0);
    for (uint32_t s = 0; s < n_states; ++s) {
        if (!is_trapped[s] || visited[s]) continue;
        const int bidx = static_cast<int>(s % 3u);
        std::vector<uint32_t> comp;
        std::deque<uint32_t> q;
        visited[s] = 1;
        q.push_back(s);
        while (!q.empty()) {
            const uint32_t cur = q.front();
            q.pop_front();
            comp.push_back(cur);
            auto try_nbr = [&](uint32_t nxt) {
                if ((nxt % 3u) == static_cast<uint32_t>(bidx) && is_trapped[nxt] && !visited[nxt]) {
                    visited[nxt] = 1;
                    q.push_back(nxt);
                }
            };
            for (uint32_t nxt : fwd[cur]) try_nbr(nxt);
            for (uint32_t nxt : bwd[cur]) try_nbr(nxt);
        }
        if (static_cast<int>(comp.size()) < opts.min_trap_nodes) continue;

        Vec3d sum{};
        bool any_other_ball_escapes = false;
        for (uint32_t st : comp) {
            const uint32_t nid = st / 3u;
            sum = v_add(sum, ways.places[nid]);
            for (int ob = 0; ob < 3; ++ob) {
                if (ob != bidx && bwd_dist[nid * 3u + static_cast<uint32_t>(ob)] >= 0) {
                    any_other_ball_escapes = true;
                }
            }
        }
        TopologyTrap tr;
        tr.kind = any_other_ball_escapes ? "ball_lock" : "one_way_dead_end";
        tr.ball = std::string(kBallsLex[static_cast<std::size_t>(bidx)]);
        tr.node_count = static_cast<int>(comp.size());
        tr.centroid = v_scale(sum, 1.0 / static_cast<double>(comp.size()));
        tr.sample = ways.places[comp.front() / 3u];
        tr.detail = any_other_ball_escapes
            ? (tr.ball + " ball cannot exit or transform back to reach finish")
            : ("one-way dead-end basin with no path to finish");
        rep.findings.push_back(tr.kind + " (" + tr.ball + ", " + std::to_string(tr.node_count) + " nodes)");
        rep.traps.push_back(std::move(tr));
        rep.status = "failed";
    }

    // 5. Evaluate declared branches: ordered waypoint reachability + finish completion.
    for (const auto& br : opts.branches) {
        TopologyBranchResult res;
        res.id = br.id;
        res.total_waypoints = static_cast<int>(br.waypoints.size());
        if (br.waypoints.empty()) {
            res.status = "failed";
            res.reason = "branch has no waypoints";
            rep.status = "failed";
            rep.findings.push_back("branch " + br.id + ": empty waypoints");
            rep.branches.push_back(std::move(res));
            continue;
        }
        std::vector<uint32_t> cur_states{start_state};
        int reached = 0;
        bool ok = true;
        for (std::size_t wi = 0; wi < br.waypoints.size(); ++wi) {
            const auto wnid = nearest_nid(ways, br.waypoints[wi], 5.5, 4.5);
            if (!wnid) {
                ok = false;
                res.reason = "waypoint " + std::to_string(wi) + " off navigable floor";
                break;
            }
            const auto d = bfs_dist(n_states, fwd, cur_states);
            std::vector<uint32_t> next_states;
            for (int b = 0; b < 3; ++b) {
                if (br.required_ball && kBallsLex[static_cast<std::size_t>(b)] != *br.required_ball) continue;
                const uint32_t st = (*wnid) * 3u + static_cast<uint32_t>(b);
                if (d[st] >= 0) next_states.push_back(st);
            }
            if (next_states.empty()) {
                ok = false;
                res.reason = "waypoint " + std::to_string(wi) + " unreachable";
                break;
            }
            ++reached;
            cur_states = std::move(next_states);
        }
        res.waypoints_reached = reached;
        res.reachable_from_start = ok;
        if (ok) {
            for (uint32_t st : cur_states) {
                if (bwd_dist[st] >= 0) {
                    res.reaches_finish = true;
                    break;
                }
            }
            if (!res.reaches_finish) res.reason = "branch dead-ends before finish";
        }
        res.status = (res.reachable_from_start && res.reaches_finish) ? "passed" : "failed";
        if (res.status != "passed") {
            rep.status = "failed";
            rep.findings.push_back("branch " + br.id + ": " + res.reason);
        }
        rep.branches.push_back(std::move(res));
    }

    // 6. Detect vertical drop shortcuts across stacked layers and check if they bypass checkpoints.
    const auto roll_from_start = bfs_dist(n_states, roll_fwd, {start_state});
    std::vector<std::pair<int, int>> cp_roll_depths;
    for (const auto& [sec, cnid] : cp_nids) {
        int best_d = std::numeric_limits<int>::max();
        for (int b = 0; b < 3; ++b) {
            const int d = roll_from_start[cnid * 3u + static_cast<uint32_t>(b)];
            if (d >= 0 && d < best_d) best_d = d;
        }
        if (best_d < std::numeric_limits<int>::max()) cp_roll_depths.emplace_back(sec, best_d);
    }

    // Deduplicate drop shortcuts spatially (10u buckets) keeping the largest detour drop per bucket.
    std::map<std::tuple<int, int, int, int>, TopologyDropShortcut> best_drops;
    for (uint32_t v = 0; v < n_states; ++v) {
        if (bwd_dist[v] < 0) continue;
        const uint32_t v_nid = v / 3u;
        const uint32_t beg = csr.graph.indptr[v];
        const uint32_t end = csr.graph.indptr[v + 1];
        for (uint32_t ei = beg; ei < end; ++ei) {
            const uint32_t u = csr.graph.indices[ei];
            if (fwd_dist[u] < 0) continue;
            const auto tag = ways.kinds[csr.edge_kind[ei]].tag;
            if (tag != autoplay::StepTag::Flight && tag != autoplay::StepTag::Fall) continue;
            const uint32_t u_nid = u / 3u;
            const auto& pu = ways.places[u_nid];
            const auto& pv = ways.places[v_nid];
            const double drop = pu.y - pv.y;
            if (drop < opts.min_shortcut_drop) continue;
            const double span = std::hypot(pv.x - pu.x, pv.z - pu.z);
            const int du = roll_from_start[u];
            const int dv = roll_from_start[v];
            if (du < 0 || dv < 0 || dv - du < 15) continue;

            TopologyDropShortcut sc;
            sc.from = pu;
            sc.to = pv;
            sc.ball = std::string(kBallsLex[u % 3u]);
            sc.drop = drop;
            sc.horizontal_span = span;
            sc.rolling_detour_steps = dv - du;
            for (const auto& [sec, cp_d] : cp_roll_depths) {
                if (du < cp_d && dv > cp_d) {
                    sc.skips_checkpoint = true;
                    sc.skipped_sector = sec;
                    break;
                }
            }
            const auto key = std::make_tuple(
                static_cast<int>(std::floor(pu.x / 10.0)), static_cast<int>(std::floor(pu.z / 10.0)),
                static_cast<int>(std::floor(pv.x / 10.0)), static_cast<int>(std::floor(pv.z / 10.0)));
            auto it = best_drops.find(key);
            if (it == best_drops.end() || sc.rolling_detour_steps > it->second.rolling_detour_steps) {
                best_drops[key] = std::move(sc);
            }
        }
    }
    for (auto& [_, sc] : best_drops) rep.drop_shortcuts.push_back(std::move(sc));

    return rep;
}

std::string RevisitOcclusionReport::to_json(bool pretty) const {
    core::JsonMutDoc doc;
    auto* d = doc.get();
    auto* root = yyjson_mut_obj(d);
    yyjson_mut_doc_set_root(d, root);
    yyjson_mut_obj_add_strcpy(d, root, "status", status.c_str());
    yyjson_mut_obj_add_int(d, root, "areas_checked", areas_checked);
    yyjson_mut_obj_add_int(d, root, "multi_visit_areas", multi_visit_areas);
    yyjson_mut_obj_add_int(d, root, "visits_checked", visits_checked);
    yyjson_mut_obj_add_int(d, root, "occluded_visits", occluded_visits);
    auto* varr = yyjson_mut_obj_add_arr(d, root, "visits");
    for (const auto& v : visits) {
        auto* o = yyjson_mut_arr_add_obj(d, varr);
        yyjson_mut_obj_add_strcpy(d, o, "area", v.area.c_str());
        yyjson_mut_obj_add_int(d, o, "visit_index", v.visit_index);
        yyjson_mut_obj_add_int(d, o, "first_frame", v.first_frame);
        yyjson_mut_obj_add_int(d, o, "last_frame", v.last_frame);
        yyjson_mut_obj_add_real(d, o, "mean_y", v.mean_y);
        yyjson_mut_obj_add_strcpy(d, o, "ball", v.ball.c_str());
        yyjson_mut_obj_add_strcpy(d, o, "status", v.status.c_str());
        yyjson_mut_obj_add_uint(d, o, "samples_tested", v.samples_tested);
        yyjson_mut_obj_add_uint(d, o, "occluded_samples", v.occluded_samples);
        yyjson_mut_obj_add_uint(d, o, "blind_spots", v.blind_spots);
        yyjson_mut_obj_add_uint(d, o, "forced_switches", v.forced_switches);
        auto* oa = yyjson_mut_obj_add_arr(d, o, "primary_occluders");
        for (const auto& name : v.primary_occluders) yyjson_mut_arr_add_strcpy(d, oa, name.c_str());
    }
    return doc.dump(pretty);
}

RevisitOcclusionReport analyze_revisit_occlusion(
    const std::vector<extract::SceneObject>& scene,
    const std::vector<TraceRow>& trace,
    const std::vector<TraceArea>& areas,
    const CameraOcclusion4WayOptions& cam_opts) {
    RevisitOcclusionReport rep;
    rep.areas_checked = static_cast<int>(areas.size());

    for (const auto& area : areas) {
        std::vector<std::pair<std::size_t, std::size_t>> segments;
        for (std::size_t i = 0; i < trace.size(); ++i) {
            const auto& p = trace[i].pos;
            const bool inside = p.x >= area.low.x && p.x <= area.high.x &&
                                p.y >= area.low.y && p.y <= area.high.y &&
                                p.z >= area.low.z && p.z <= area.high.z;
            if (!inside) continue;
            if (!segments.empty() && segments.back().second + 1 == i &&
                trace[i].frame == trace[i - 1].frame + 1 &&
                v_dist(p, trace[i - 1].pos) < 10.0) {
                segments.back().second = i;
            } else {
                segments.emplace_back(i, i);
            }
        }
        if (segments.size() >= 2) ++rep.multi_visit_areas;

        for (std::size_t vi = 0; vi < segments.size(); ++vi) {
            const auto [beg, end] = segments[vi];
            std::vector<TrackCameraSample> samples;
            double sum_y = 0.0;
            Vec3d last_sampled{};
            bool has_last = false;
            for (std::size_t k = beg; k <= end; ++k) {
                const auto& r = trace[k];
                sum_y += r.pos.y;
                if (has_last && k < end && v_dist(r.pos, last_sampled) < std::max(0.5, cam_opts.sample_step))
                    continue;
                TrackCameraSample s;
                // TrackCameraSample expects surface elevation (ball center - 2.0 Y).
                s.position = {r.pos.x, r.pos.y - 2.0, r.pos.z};
                s.label = area.name + "/visit_" + std::to_string(vi + 1);
                s.chain_id = s.label;
                s.frame = r.frame;
                samples.push_back(std::move(s));
                last_sampled = r.pos;
                has_last = true;
            }
            if (samples.empty()) continue;

            const auto cam = analyze_camera_occlusion_4way(scene, samples, cam_opts);
            RevisitVisitOcclusion vo;
            vo.area = area.name;
            vo.visit_index = static_cast<int>(vi + 1);
            vo.first_frame = trace[beg].frame;
            vo.last_frame = trace[end].frame;
            vo.mean_y = sum_y / static_cast<double>(end - beg + 1);
            vo.ball = trace[beg].object_name;
            vo.status = cam.status;
            vo.samples_tested = cam.samples_tested;
            vo.occluded_samples = cam.occluded_samples;
            vo.blind_spots = cam.blind_spots;
            vo.forced_switches = cam.forced_switches;
            std::set<std::string> occs;
            for (const auto& f : cam.all_findings) {
                if (!f.primary_occluder.empty()) occs.insert(f.primary_occluder);
            }
            vo.primary_occluders.assign(occs.begin(), occs.end());

            ++rep.visits_checked;
            if (vo.blind_spots > 0 || vo.occluded_samples > 0) ++rep.occluded_visits;
            if (vo.status == "failed") rep.status = "failed";
            else if (vo.status == "review" && rep.status == "passed") rep.status = "review";
            rep.visits.push_back(std::move(vo));
        }
    }
    return rep;
}

} // namespace btk::verify
