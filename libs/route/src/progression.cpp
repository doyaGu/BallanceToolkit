#include "btk/route/progression.hpp"

#include <algorithm>
#include <cstdint>
#include <deque>
#include <map>
#include <set>
#include <stdexcept>
#include <unordered_map>

namespace btk::route {

namespace {

std::vector<std::string> parse_unique_ids(yyjson_val* arr, const char* label, bool allow_missing = false) {
    if (!arr) {
        if (allow_missing) return {};
        throw std::invalid_argument(std::string(label) + " must be a list of unique names");
    }
    if (!yyjson_is_arr(arr)) {
        throw std::invalid_argument(std::string(label) + " must be a list of unique names");
    }
    std::vector<std::string> out;
    std::set<std::string> seen;
    std::size_t idx, max;
    yyjson_val* v;
    yyjson_arr_foreach(arr, idx, max, v) {
        if (!yyjson_is_str(v)) {
            throw std::invalid_argument(std::string(label) + " must be a list of unique names");
        }
        std::string s(yyjson_get_str(v), yyjson_get_len(v));
        bool non_space = false;
        for (char c : s) if (!std::isspace(static_cast<unsigned char>(c))) { non_space = true; break; }
        if (!non_space || !seen.insert(s).second) {
            throw std::invalid_argument(std::string(label) + " must be a list of unique names");
        }
        out.push_back(std::move(s));
    }
    return out;
}

using FlagSet = std::vector<uint64_t>; // arbitrary-size bitset (1 word for <= 64 flags)

FlagSet make_flagset(std::size_t words) { return FlagSet(words, 0ull); }

void set_bit(FlagSet& fs, std::size_t bit) {
    fs[bit >> 6] |= (1ull << (bit & 63u));
}

bool contains_all(const FlagSet& state, const FlagSet& need) noexcept {
    for (std::size_t i = 0; i < state.size(); ++i) {
        if ((state[i] & need[i]) != need[i]) return false;
    }
    return true;
}

bool intersects_any(const FlagSet& state, const FlagSet& block) noexcept {
    for (std::size_t i = 0; i < state.size(); ++i) {
        if ((state[i] & block[i]) != 0ull) return true;
    }
    return false;
}

FlagSet apply_flags(const FlagSet& state, const FlagSet& remove, const FlagSet& add) {
    FlagSet out = state;
    for (std::size_t i = 0; i < out.size(); ++i) {
        out[i] = (out[i] & ~remove[i]) | add[i];
    }
    return out;
}

} // namespace

std::string ProgressionReport::to_json(bool pretty) const {
    btk::core::JsonMutDoc doc;
    yyjson_mut_val* root = yyjson_mut_obj(doc.get());
    yyjson_mut_doc_set_root(doc.get(), root);
    yyjson_mut_obj_add_strcpy(doc.get(), root, "status", status.c_str());
    if (!scope.empty()) yyjson_mut_obj_add_strcpy(doc.get(), root, "scope", scope.c_str());
    if (!reason.empty()) yyjson_mut_obj_add_strcpy(doc.get(), root, "reason", reason.c_str());
    yyjson_mut_obj_add_int(doc.get(), root, "states", states);
    if (status != "unavailable") {
        yyjson_mut_obj_add_int(doc.get(), root, "transitions", transitions);
        yyjson_mut_obj_add_int(doc.get(), root, "finishes", finishes);
        if (shortest.has_value()) {
            yyjson_mut_val* sa = yyjson_mut_arr(doc.get());
            for (const auto& s : *shortest) yyjson_mut_arr_add_strcpy(doc.get(), sa, s.c_str());
            yyjson_mut_obj_add_val(doc.get(), root, "shortest", sa);
        } else {
            yyjson_mut_obj_add_null(doc.get(), root, "shortest");
        }
        yyjson_mut_val* ur = yyjson_mut_arr(doc.get());
        for (const auto& s : unreachable_regions) yyjson_mut_arr_add_strcpy(doc.get(), ur, s.c_str());
        yyjson_mut_obj_add_val(doc.get(), root, "unreachable_regions", ur);

        yyjson_mut_val* ue = yyjson_mut_arr(doc.get());
        for (const auto& s : unreachable_edges) yyjson_mut_arr_add_strcpy(doc.get(), ue, s.c_str());
        yyjson_mut_obj_add_val(doc.get(), root, "unreachable_edges", ue);

        yyjson_mut_obj_add_int(doc.get(), root, "trapped_states", trapped_states);
        if (shortest_trap) {
            auto path = yyjson_mut_obj_add_arr(doc.get(), root, "shortest_trap");
            for (auto& op : *shortest_trap) yyjson_mut_arr_add_strcpy(doc.get(), path, op.c_str());
        }
        yyjson_mut_val* exa = yyjson_mut_arr(doc.get());
        for (const auto& ex : examples) {
            yyjson_mut_val* eo = yyjson_mut_obj(doc.get());
            yyjson_mut_obj_add_strcpy(doc.get(), eo, "region", ex.region.c_str());
            yyjson_mut_obj_add_int(doc.get(), eo, "sector", ex.sector);
            yyjson_mut_val* fa = yyjson_mut_arr(doc.get());
            for (const auto& f : ex.flags) yyjson_mut_arr_add_strcpy(doc.get(), fa, f.c_str());
            yyjson_mut_obj_add_val(doc.get(), eo, "flags", fa);
            yyjson_mut_val* pa = yyjson_mut_arr(doc.get());
            for (const auto& p : ex.path) yyjson_mut_arr_add_strcpy(doc.get(), pa, p.c_str());
            yyjson_mut_obj_add_val(doc.get(), eo, "path", pa);
            yyjson_mut_arr_append(exa, eo);
        }
        yyjson_mut_obj_add_val(doc.get(), root, "examples", exa);
    }
    return doc.dump(pretty);
}

ProgressionReport analyze_progression(
    yyjson_val* spec_obj,
    std::optional<int> sectors,
    int limit, const ProgressionQuery& query) {
    if (!spec_obj || !yyjson_is_obj(spec_obj)) {
        throw std::invalid_argument("progression accepts regions, start, finish, flags, initial and edges");
    }
    static const std::set<std::string_view> kAllowedTop = {
        "regions", "start", "finish", "flags", "initial", "edges",
    };
    {
        std::size_t idx, max;
        yyjson_val *k, *v;
        yyjson_obj_foreach(spec_obj, idx, max, k, v) {
            if (!kAllowedTop.contains(std::string_view(yyjson_get_str(k), yyjson_get_len(k)))) {
                throw std::invalid_argument("progression accepts regions, start, finish, flags, initial and edges");
            }
        }
    }

    yyjson_val* regions_val = yyjson_obj_get(spec_obj, "regions");
    if (!regions_val || !yyjson_is_obj(regions_val) || yyjson_obj_size(regions_val) == 0) {
        throw std::invalid_argument("regions maps each region name to its sector");
    }
    std::vector<std::string> region_names;
    std::map<std::string, int> region_to_id;
    std::vector<int> region_sector;
    {
        std::size_t idx, max;
        yyjson_val *k, *v;
        yyjson_obj_foreach(regions_val, idx, max, k, v) {
            std::string rname(yyjson_get_str(k), yyjson_get_len(k));
            if (rname.empty() || !yyjson_is_int(v)) {
                throw std::invalid_argument("Each region needs a valid sector number");
            }
            const int sec = static_cast<int>(yyjson_get_sint(v));
            if (sec < 1 || (sectors.has_value() && sec > *sectors)) {
                throw std::invalid_argument("Each region needs a valid sector number");
            }
            region_to_id[rname] = static_cast<int>(region_names.size());
            region_names.push_back(std::move(rname));
            region_sector.push_back(sec);
        }
    }

    const auto start_opt = btk::core::json_str(spec_obj, "start");
    const auto finish_list = parse_unique_ids(yyjson_obj_get(spec_obj, "finish"), "finish");
    if (!start_opt.has_value() || !region_to_id.contains(std::string(*start_opt)) || finish_list.empty()) {
        throw std::invalid_argument("start and finish must be declared regions");
    }
    const int start_id = region_to_id.at(std::string(*start_opt));
    std::vector<bool> is_finish(region_names.size(), false);
    for (const auto& f : finish_list) {
        auto it = region_to_id.find(f);
        if (it == region_to_id.end()) {
            throw std::invalid_argument("start and finish must be declared regions");
        }
        is_finish[static_cast<std::size_t>(it->second)] = true;
    }

    const auto flag_list = parse_unique_ids(yyjson_obj_get(spec_obj, "flags"), "flags", true);
    std::map<std::string, std::size_t> flag_to_bit;
    for (std::size_t i = 0; i < flag_list.size(); ++i) flag_to_bit[flag_list[i]] = i;
    const std::size_t flag_words = std::max<std::size_t>(1, (flag_list.size() + 63) / 64);

    const auto initial_list = parse_unique_ids(yyjson_obj_get(spec_obj, "initial"), "initial", true);
    FlagSet initial_bits = make_flagset(flag_words);
    for (const auto& f : initial_list) {
        auto it = flag_to_bit.find(f);
        if (it == flag_to_bit.end()) throw std::invalid_argument("Unknown initial flags");
        set_bit(initial_bits, it->second);
    }

    yyjson_val* edges_val = yyjson_obj_get(spec_obj, "edges");
    if (!edges_val || !yyjson_is_arr(edges_val) || yyjson_arr_size(edges_val) == 0) {
        throw std::invalid_argument("progression needs edges");
    }

    struct Edge {
        int name_idx = 0;
        int dst = 0;
        FlagSet need;
        FlagSet block;
        FlagSet add;
        FlagSet remove;
    };
    std::vector<std::vector<Edge>> adj(region_names.size());
    std::vector<std::string> edge_names;
    std::set<std::string> edge_name_set;
    std::vector<bool> optional, automatic;
    static const std::set<std::string_view> kAllowedEdge = {
        "id", "from", "to", "needs", "excludes", "set", "clear", "both", "optional", "automatic",
    };

    std::size_t eidx, emax;
    yyjson_val* ev;
    yyjson_arr_foreach(edges_val, eidx, emax, ev) {
        if (!yyjson_is_obj(ev)) {
            throw std::invalid_argument("Edge accepts id, from, to, needs, excludes, set, clear and both");
        }
        std::size_t ki, km;
        yyjson_val *ek, *ekv;
        yyjson_obj_foreach(ev, ki, km, ek, ekv) {
            if (!kAllowedEdge.contains(std::string_view(yyjson_get_str(ek), yyjson_get_len(ek)))) {
                throw std::invalid_argument("Edge accepts id, from, to, needs, excludes, set, clear and both");
            }
        }
        const auto name_opt = btk::core::json_str(ev, "id");
        const auto src_opt = btk::core::json_str(ev, "from");
        const auto dst_opt = btk::core::json_str(ev, "to");
        if (!name_opt.has_value() || name_opt->empty() ||
            !src_opt.has_value() || src_opt->empty() ||
            !dst_opt.has_value() || dst_opt->empty() ||
            !edge_name_set.insert(std::string(*name_opt)).second) {
            throw std::invalid_argument("Every edge needs a unique id, from and to");
        }
        const auto sit = region_to_id.find(std::string(*src_opt));
        const auto dit = region_to_id.find(std::string(*dst_opt));
        bool both = false;
        if (yyjson_val* bv = yyjson_obj_get(ev, "both"); bv) {
            if (!yyjson_is_bool(bv)) throw std::invalid_argument(std::string(*name_opt) + ": invalid region or both flag");
            both = yyjson_get_bool(bv);
        }
        if (sit == region_to_id.end() || dit == region_to_id.end()) {
            throw std::invalid_argument(std::string(*name_opt) + ": invalid region or both flag");
        }

        auto to_bits = [&](const char* field) {
            FlagSet fs = make_flagset(flag_words);
            for (const auto& f : parse_unique_ids(yyjson_obj_get(ev, field), field, true)) {
                auto fit = flag_to_bit.find(f);
                if (fit == flag_to_bit.end()) {
                    throw std::invalid_argument(std::string(*name_opt) + ": unknown or contradictory flags");
                }
                set_bit(fs, fit->second);
            }
            return fs;
        };
        const FlagSet need = to_bits("needs");
        const FlagSet block = to_bits("excludes");
        const FlagSet add = to_bits("set");
        const FlagSet remove = to_bits("clear");
        if (intersects_any(need, block) || intersects_any(add, remove)) {
            throw std::invalid_argument(std::string(*name_opt) + ": unknown or contradictory flags");
        }
        const int nidx = static_cast<int>(edge_names.size());
        if (auto v = yyjson_obj_get(ev,"optional"); v && !yyjson_is_bool(v))
            throw std::invalid_argument("optional must be boolean");
        optional.push_back(yyjson_is_true(yyjson_obj_get(ev,"optional")));
        auto forced = yyjson_obj_get(ev, "automatic");
        if (forced && !yyjson_is_bool(forced)) throw std::invalid_argument("automatic must be boolean");
        automatic.push_back(yyjson_is_true(forced));
        edge_names.emplace_back(*name_opt);
        adj[static_cast<std::size_t>(sit->second)].push_back(Edge{nidx, dit->second, need, block, add, remove});
        if (both) {
            adj[static_cast<std::size_t>(dit->second)].push_back(Edge{nidx, sit->second, need, block, add, remove});
        }
    }

    auto observed = query.observed;
    observed.insert(query.order.begin(), query.order.end());
    for (auto& id : observed)
        if (!edge_name_set.contains(id)) throw std::invalid_argument("unknown observed action " + id);
    for (auto& id : query.disabled)
        if (!edge_name_set.contains(id)) throw std::invalid_argument("unknown disabled action " + id);

    struct State {
        int region = 0;
        FlagSet flags;
        std::size_t matched = 0;
        bool operator<(const State& o) const noexcept {
            if (region != o.region) return region < o.region;
            if (matched != o.matched) return matched < o.matched;
            return flags < o.flags;
        }
    };

    std::vector<State> nodes;
    std::vector<int> parent_id;
    std::vector<int> parent_edge;
    std::map<State, int> state_to_id;
    std::vector<std::vector<int>> reverse_adj;

    const State root_state{start_id, initial_bits};
    state_to_id[root_state] = 0;
    nodes.push_back(root_state);
    parent_id.push_back(-1);
    parent_edge.push_back(-1);
    reverse_adj.emplace_back();

    std::deque<int> q{0};
    std::vector<int> goals;
    std::vector<bool> edge_used(edge_names.size(), false);
    int transitions = 0;

    while (!q.empty()) {
        const int nid = q.front();
        q.pop_front();
        const int reg = nodes[static_cast<std::size_t>(nid)].region;
        if (is_finish[static_cast<std::size_t>(reg)]) {
            if (nodes[nid].matched == query.order.size()) goals.push_back(nid);
            continue;
        }
        const FlagSet cur_flags = nodes[static_cast<std::size_t>(nid)].flags;
        const auto& outgoing = adj[static_cast<std::size_t>(reg)];
        auto enabled = [&](const Edge& e) {
            return contains_all(cur_flags, e.need) && !intersects_any(cur_flags, e.block) &&
                   !query.disabled.contains(edge_names[e.name_idx]);
        };
        // Forced contacts are evaluated before filtering for a requested action order.
        // An incompatible observation cannot turn a mandatory pad into a bypass.
        const bool forced = std::any_of(outgoing.begin(), outgoing.end(), [&](const Edge& e) {
            return automatic[e.name_idx] && enabled(e);
        });
        for (const auto& e : outgoing) {
            if ((forced && !automatic[e.name_idx]) || !enabled(e)) continue;
            const auto& op = edge_names[e.name_idx];
            auto matched = nodes[nid].matched;
            if (matched < query.order.size() && observed.contains(op)) {
                if (op != query.order[matched]) continue;
                ++matched;
            }
            State child{e.dst, apply_flags(cur_flags, e.remove, e.add), matched};
            int cid = -1;
            auto it = state_to_id.find(child);
            if (it == state_to_id.end()) {
                if (static_cast<int>(nodes.size()) >= limit) {
                    ProgressionReport rep;
                    rep.status = "unavailable";
                    rep.states = static_cast<int>(nodes.size());
                    rep.reason = "State budget exhausted";
                    return rep;
                }
                cid = static_cast<int>(nodes.size());
                state_to_id.emplace(child, cid);
                nodes.push_back(std::move(child));
                parent_id.push_back(nid);
                parent_edge.push_back(e.name_idx);
                reverse_adj.emplace_back();
                q.push_back(cid);
            } else {
                cid = it->second;
            }
            reverse_adj[static_cast<std::size_t>(cid)].push_back(nid);
            ++transitions;
            edge_used[static_cast<std::size_t>(e.name_idx)] = true;
        }
    }

    std::vector<bool> good(nodes.size(), false);
    for (int g : goals) {
        good[static_cast<std::size_t>(g)] = true;
        q.push_back(g);
    }
    while (!q.empty()) {
        const int cur = q.front();
        q.pop_front();
        for (int p : reverse_adj[static_cast<std::size_t>(cur)]) {
            if (!good[static_cast<std::size_t>(p)]) {
                good[static_cast<std::size_t>(p)] = true;
                q.push_back(p);
            }
        }
    }

    auto witness = [&](int nid) {
        std::vector<std::string> path;
        for (int cur = nid; parent_id[static_cast<std::size_t>(cur)] >= 0;
             cur = parent_id[static_cast<std::size_t>(cur)]) {
            path.push_back(edge_names[static_cast<std::size_t>(parent_edge[static_cast<std::size_t>(cur)])]);
        }
        std::reverse(path.begin(), path.end());
        return path;
    };

    auto decode_flags = [&](const FlagSet& fs) {
        std::vector<std::string> out;
        for (std::size_t i = 0; i < flag_list.size(); ++i) {
            if ((fs[i >> 6] & (1ull << (i & 63u))) != 0ull) out.push_back(flag_list[i]);
        }
        std::sort(out.begin(), out.end());
        return out;
    };

    std::vector<bool> region_seen(region_names.size(), false);
    std::vector<int> traps;
    for (std::size_t i = 0; i < nodes.size(); ++i) {
        region_seen[static_cast<std::size_t>(nodes[i].region)] = true;
        if (!good[i]) traps.push_back(static_cast<int>(i));
    }

    ProgressionReport rep;
    rep.scope = "Declared transitions only. Does not prove geometry, physics or respawn behavior.";
    rep.states = static_cast<int>(nodes.size());
    rep.transitions = transitions;
    rep.finishes = static_cast<int>(goals.size());
    if (!goals.empty()) rep.shortest = witness(goals[0]);
    for (std::size_t i = 0; i < region_names.size(); ++i) {
        if (!region_seen[i]) rep.unreachable_regions.push_back(region_names[i]);
    }
    std::sort(rep.unreachable_regions.begin(), rep.unreachable_regions.end());
    for (std::size_t i = 0; i < edge_names.size(); ++i) {
        if (!edge_used[i] && !optional[i]) rep.unreachable_edges.push_back(edge_names[i]);
    }
    std::sort(rep.unreachable_edges.begin(), rep.unreachable_edges.end());
    rep.trapped_states = static_cast<int>(traps.size());
    // BFS discovery order minimizes the number of actions, including resets.
    if (!traps.empty()) rep.shortest_trap = witness(traps.front());
    for (std::size_t i = 0; i < std::min<std::size_t>(5, traps.size()); ++i) {
        const auto& st = nodes[static_cast<std::size_t>(traps[i])];
        rep.examples.push_back(ProgressionTrapExample{
            region_names[static_cast<std::size_t>(st.region)],
            region_sector[static_cast<std::size_t>(st.region)],
            decode_flags(st.flags),
            witness(traps[i]),
        });
    }
    const bool ok = traps.empty() && rep.unreachable_regions.empty() && rep.unreachable_edges.empty();
    rep.status = ok ? "passed" : "failed";
    return rep;
}

} // namespace btk::route
