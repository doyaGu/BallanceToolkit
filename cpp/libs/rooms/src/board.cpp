#include "btk/rooms/board.hpp"

#include "btk/core/json_util.hpp"

#include <deque>
#include <stdexcept>

namespace btk::rooms {

RoomBoard::RoomBoard(std::string name) : name_(std::move(name)) {}

void RoomBoard::add_tile(RoomTile tile) {
    if (tiles_.contains(tile.coord)) {
        throw std::invalid_argument("duplicate tile coordinate in RoomBoard");
    }
    tiles_.emplace(tile.coord, std::move(tile));
}

void RoomBoard::add_link(RoomLink link) {
    (void)RoomCatalog::instance().require_link(link.kind);
    if (!tiles_.contains(link.u) || !tiles_.contains(link.v)) {
        throw std::invalid_argument("RoomBoard link references undeclared tile");
    }
    links_.push_back(std::move(link));
}

void RoomBoard::add_box(RoomBox box) {
    if (!tiles_.contains(box.tile)) {
        throw std::invalid_argument("RoomBoard box references undeclared tile");
    }
    boxes_.push_back(std::move(box));
}

btk::core::Vec3d RoomBoard::tile_center(TileCoord coord) const noexcept {
    const auto& g = RoomCatalog::instance().geometry();
    return {
        static_cast<double>(std::get<0>(coord)) * g.tile,
        static_cast<double>(std::get<2>(coord)) * g.deck_height,
        static_cast<double>(std::get<1>(coord)) * g.tile,
    };
}

RoomBoardSemantics RoomBoard::analyze_semantics() const {
    RoomBoardSemantics sem;
    const auto& cat = RoomCatalog::instance();
    std::optional<TileCoord> start_tile;
    std::set<TileCoord> finish_tiles;
    for (const auto& [coord, t] : tiles_) {
        if (t.role == "start") start_tile = coord;
        if (t.role == "finish") finish_tiles.insert(coord);
    }
    if (!start_tile.has_value()) {
        sem.errors.push_back("board has no start tile");
        return sem;
    }
    if (finish_tiles.empty()) {
        sem.errors.push_back("board has no finish tile");
    }

    std::map<TileCoord, std::vector<TileCoord>> adj;
    for (const auto& lk : links_) {
        const auto& spec = cat.require_link(lk.kind);
        if (spec.requires_latch && (!lk.latch_id.has_value() || lk.latch_id->empty())) {
            sem.errors.push_back("link '" + lk.id + "' (" + lk.kind + ") requires a latch_id");
        }
        adj[lk.u].push_back(lk.v);
        if (!spec.directed) {
            adj[lk.v].push_back(lk.u);
        }
    }

    std::deque<TileCoord> q{*start_tile};
    sem.reachable_tiles.insert(*start_tile);
    while (!q.empty()) {
        const auto cur = q.front();
        q.pop_front();
        if (finish_tiles.contains(cur)) sem.start_reaches_finish = true;
        if (auto it = adj.find(cur); it != adj.end()) {
            for (const auto& nxt : it->second) {
                if (sem.reachable_tiles.insert(nxt).second) q.push_back(nxt);
            }
        }
    }
    if (!finish_tiles.empty() && !sem.start_reaches_finish) {
        sem.errors.push_back("finish tile is unreachable from start tile");
    }
    return sem;
}

std::string RoomBoardSemantics::to_json(bool pretty) const {
    btk::core::JsonMutDoc doc;
    yyjson_mut_val* root = yyjson_mut_obj(doc.get());
    yyjson_mut_doc_set_root(doc.get(), root);
    yyjson_mut_obj_add_bool(doc.get(), root, "start_reaches_finish", start_reaches_finish);
    yyjson_mut_obj_add_uint(doc.get(), root, "reachable_tile_count", reachable_tiles.size());
    yyjson_mut_val* errs = yyjson_mut_arr(doc.get());
    for (const auto& e : errors) yyjson_mut_arr_add_strcpy(doc.get(), errs, e.c_str());
    yyjson_mut_obj_add_val(doc.get(), root, "errors", errs);
    return doc.dump(pretty);
}

std::string RoomBoard::compile_gameplay_semantics_json(bool pretty) const {
    btk::core::JsonMutDoc doc;
    yyjson_mut_val* root = yyjson_mut_obj(doc.get());
    yyjson_mut_doc_set_root(doc.get(), root);
    yyjson_mut_obj_add_int(doc.get(), root, "schema_version", 1);
    yyjson_mut_obj_add_strcpy(doc.get(), root, "name", name_.c_str());

    yyjson_mut_val* goals = yyjson_mut_arr(doc.get());
    int gidx = 0;
    for (const auto& [coord, t] : tiles_) {
        if (t.role != "checkpoint" && t.role != "finish") continue;
        const auto c = tile_center(coord);
        yyjson_mut_val* g = yyjson_mut_obj(doc.get());
        const std::string gid = "goal_" + std::to_string(++gidx);
        yyjson_mut_obj_add_strcpy(doc.get(), g, "subgoal_id", gid.c_str());
        yyjson_mut_obj_add_strcpy(doc.get(), g, "kind", t.role.c_str());
        yyjson_mut_obj_add_int(doc.get(), g, "sector", t.sector);
        yyjson_mut_val* tgt = yyjson_mut_arr(doc.get());
        yyjson_mut_arr_add_real(doc.get(), tgt, c.x);
        yyjson_mut_arr_add_real(doc.get(), tgt, c.y);
        yyjson_mut_arr_add_real(doc.get(), tgt, c.z);
        yyjson_mut_obj_add_val(doc.get(), g, "target", tgt);
        yyjson_mut_obj_add_real(doc.get(), g, "radius", 2.6);
        yyjson_mut_arr_append(goals, g);
    }
    yyjson_mut_obj_add_val(doc.get(), root, "subgoals", goals);
    return doc.dump(pretty);
}

} // namespace btk::rooms
