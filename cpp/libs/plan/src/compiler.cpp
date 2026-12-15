#include "btk/plan/compiler.hpp"

#include "btk/core/shadow.hpp"

#include <algorithm>
#include <cmath>
#include <fstream>
#include <map>
#include <stdexcept>

namespace btk::plan {

namespace {

int heading_str_to_idx(std::string_view h) {
    if (h == "+x") return 0;
    if (h == "-z") return 1;
    if (h == "-x") return 2;
    if (h == "+z") return 3;
    return 0;
}

} // namespace

PlanResult plan_level_graph_text(std::string_view graph_json_text, int max_expansions) {
    auto doc = btk::core::JsonDoc::parse(graph_json_text);
    yyjson_val* root = doc.root();
    if (!root || !yyjson_is_obj(root)) {
        throw std::invalid_argument("level_graph.json root must be a JSON object");
    }

    const auto& cat = PlanCatalog::instance();
    const std::string name = std::string(btk::core::json_str(root, "name").value_or("PlannedLevel"));
    const std::string start_heading = std::string(btk::core::json_str(root, "heading").value_or("-x"));

    // Hash the input bytes via core::geometry_digest (deterministic SHA-256)
    std::vector<uint32_t> hash_words;
    hash_words.reserve((graph_json_text.size() + 3) / 4);
    for (std::size_t i = 0; i < graph_json_text.size(); i += 4) {
        uint32_t w = 0;
        for (std::size_t k = 0; k < 4 && i + k < graph_json_text.size(); ++k) {
            w |= static_cast<uint32_t>(static_cast<uint8_t>(graph_json_text[i + k])) << (k * 8);
        }
        hash_words.push_back(w);
    }
    const std::string graph_sha = btk::core::geometry_digest({}, hash_words);

    struct NodeData {
        std::string id;
        std::string kind;
        int sector = 1;
        btk::core::Vec3d pos{};
        int heading = 0;
    };
    std::map<std::string, NodeData> nodes;
    std::vector<std::string> node_order;
    int max_sector = 1;

    if (yyjson_val* narr = yyjson_obj_get(root, "nodes"); narr && yyjson_is_arr(narr)) {
        std::size_t i, m;
        yyjson_val* nv;
        yyjson_arr_foreach(narr, i, m, nv) {
            if (!yyjson_is_obj(nv)) continue;
            NodeData nd;
            nd.id = std::string(btk::core::json_str(nv, "id").value_or("n" + std::to_string(i)));
            nd.kind = std::string(btk::core::json_str(nv, "kind").value_or("area"));
            (void)cat.require_node_kind(nd.kind);
            nd.sector = static_cast<int>(btk::core::json_int(nv, "sector").value_or(1));
            max_sector = std::max(max_sector, nd.sector);
            if (yyjson_val* pv = yyjson_obj_get(nv, "position"); pv && yyjson_is_arr(pv) && yyjson_arr_size(pv) == 3) {
                nd.pos = {yyjson_get_num(yyjson_arr_get(pv, 0)),
                          yyjson_get_num(yyjson_arr_get(pv, 1)),
                          yyjson_get_num(yyjson_arr_get(pv, 2))};
            }
            nd.heading = heading_str_to_idx(btk::core::json_str(nv, "heading").value_or(start_heading));
            node_order.push_back(nd.id);
            nodes.emplace(nd.id, std::move(nd));
        }
    }

    PlanResult out;
    out.graph_sha256 = graph_sha;
    out.planner_id = planner_identity();
    out.sectors = max_sector;

    // Route edges via 3D A*
    std::vector<std::vector<double>> sector_road_lengths(static_cast<std::size_t>(max_sector));
    if (yyjson_val* earr = yyjson_obj_get(root, "edges"); earr && yyjson_is_arr(earr)) {
        std::size_t i, m;
        yyjson_val* ev;
        yyjson_arr_foreach(earr, i, m, ev) {
            if (!yyjson_is_obj(ev)) continue;
            const std::string eid = std::string(btk::core::json_str(ev, "id").value_or("e" + std::to_string(i)));
            const std::string ekind = std::string(btk::core::json_str(ev, "kind").value_or("road"));
            (void)cat.require_edge_kind(ekind);
            const std::string from = std::string(btk::core::json_str(ev, "from").value_or(""));
            const std::string to = std::string(btk::core::json_str(ev, "to").value_or(""));
            auto fit = nodes.find(from);
            auto tit = nodes.find(to);
            if (fit != nodes.end() && tit != nodes.end()) {
                auto routed = route_corridor_3d(
                    fit->second.pos, fit->second.heading,
                    tit->second.pos, tit->second.heading,
                    {}, cat.router_profile(), max_expansions);
                const int sidx = std::clamp(fit->second.sector, 1, max_sector) - 1;
                if (routed.has_value()) {
                    const double len = std::max(5.0, static_cast<double>(routed->steps.size()) * 5.0);
                    sector_road_lengths[static_cast<std::size_t>(sidx)].push_back(len);
                    out.corridors.emplace(eid, std::move(*routed));
                } else {
                    const double dist = std::max(5.0, std::round(btk::core::v_dist(fit->second.pos, tit->second.pos) / 5.0) * 5.0);
                    sector_road_lengths[static_cast<std::size_t>(sidx)].push_back(dist);
                }
            }
        }
    }

    // Emit valid route.json
    btk::core::JsonMutDoc rdoc;
    yyjson_mut_val* rroot = yyjson_mut_obj(rdoc.get());
    yyjson_mut_doc_set_root(rdoc.get(), rroot);
    yyjson_mut_obj_add_int(rdoc.get(), rroot, "schema_version", 1);
    yyjson_mut_obj_add_strcpy(rdoc.get(), rroot, "name", name.c_str());

    yyjson_mut_val* st = yyjson_mut_obj(rdoc.get());
    double sx = 0.0, sy = 0.0, sz = 0.0;
    if (!node_order.empty()) {
        const auto& n0 = nodes.at(node_order.front());
        sx = n0.pos.x; sy = n0.pos.y; sz = n0.pos.z;
    }
    yyjson_mut_obj_add_real(rdoc.get(), st, "x", sx);
    yyjson_mut_obj_add_real(rdoc.get(), st, "y", sy);
    yyjson_mut_obj_add_real(rdoc.get(), st, "z", sz);
    yyjson_mut_obj_add_strcpy(rdoc.get(), st, "heading", start_heading.c_str());
    yyjson_mut_obj_add_val(rdoc.get(), rroot, "start", st);

    yyjson_mut_val* secs = yyjson_mut_arr(rdoc.get());
    for (int s = 0; s < max_sector; ++s) {
        yyjson_mut_val* pieces = yyjson_mut_arr(rdoc.get());
        const auto& lens = sector_road_lengths[static_cast<std::size_t>(s)];
        if (lens.empty()) {
            yyjson_mut_val* p = yyjson_mut_obj(rdoc.get());
            yyjson_mut_obj_add_real(rdoc.get(), p, "road", 20.0);
            yyjson_mut_arr_append(pieces, p);
        } else {
            for (double len : lens) {
                yyjson_mut_val* p = yyjson_mut_obj(rdoc.get());
                yyjson_mut_obj_add_real(rdoc.get(), p, "road", len);
                yyjson_mut_arr_append(pieces, p);
            }
        }
        yyjson_mut_arr_append(secs, pieces);
    }
    yyjson_mut_obj_add_val(rdoc.get(), rroot, "sectors", secs);
    out.route_json = rdoc.dump(true);
    return out;
}

PlanResult plan_level_graph_file(const std::filesystem::path& graph_json_path, int max_expansions) {
    std::ifstream in(graph_json_path);
    if (!in) throw std::runtime_error("cannot open level_graph.json: " + graph_json_path.string());
    std::string text((std::istreambuf_iterator<char>(in)), std::istreambuf_iterator<char>());
    return plan_level_graph_text(text, max_expansions);
}

} // namespace btk::plan
