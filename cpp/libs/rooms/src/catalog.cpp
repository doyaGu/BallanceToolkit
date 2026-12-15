#include "btk/rooms/catalog.hpp"

#include "btk/core/embedded_assets.hpp"

#include <stdexcept>

namespace btk::rooms {

RoomCatalog::RoomCatalog(yyjson_val* root) {
    if (!root || !yyjson_is_obj(root)) {
        throw std::runtime_error("room_catalog.json root must be an object");
    }
    if (yyjson_val* g = yyjson_obj_get(root, "geometry"); g && yyjson_is_obj(g)) {
        geometry_.tile = btk::core::json_num(g, "tile").value_or(10.0);
        geometry_.wall_thickness = btk::core::json_num(g, "wall_thickness").value_or(1.0);
        geometry_.wall_height = btk::core::json_num(g, "wall_height").value_or(5.0);
        geometry_.floor_depth = btk::core::json_num(g, "floor_depth").value_or(5.0);
        geometry_.lintel_bottom = btk::core::json_num(g, "lintel_bottom").value_or(5.0);
        geometry_.lintel_top = btk::core::json_num(g, "lintel_top").value_or(8.0);
        geometry_.box_size = btk::core::json_num(g, "box_size").value_or(4.0);
        geometry_.pit_width = btk::core::json_num(g, "pit_width").value_or(5.0);
        geometry_.pit_depth = btk::core::json_num(g, "pit_depth").value_or(5.0);
        geometry_.pit_well_len = btk::core::json_num(g, "pit_well_len").value_or(5.0);
        geometry_.pit_slot_len = btk::core::json_num(g, "pit_slot_len").value_or(5.0);
        geometry_.deck_height = btk::core::json_num(g, "deck_height").value_or(10.0);
        geometry_.stopper_thickness = btk::core::json_num(g, "stopper_thickness").value_or(1.0);
        geometry_.stopper_y_bottom = btk::core::json_num(g, "stopper_y_bottom").value_or(0.0);
        geometry_.stopper_y_top = btk::core::json_num(g, "stopper_y_top").value_or(5.0);
        if (yyjson_val* dpb = yyjson_obj_get(g, "default_push_balls"); dpb && yyjson_is_arr(dpb)) {
            std::size_t i, m;
            yyjson_val* v;
            yyjson_arr_foreach(dpb, i, m, v) {
                if (yyjson_is_str(v)) geometry_.default_push_balls.emplace_back(yyjson_get_str(v), yyjson_get_len(v));
            }
        }
    }
    if (yyjson_val* links = yyjson_obj_get(root, "links"); links && yyjson_is_obj(links)) {
        std::size_t i, m;
        yyjson_val *k, *v;
        yyjson_obj_foreach(links, i, m, k, v) {
            if (!yyjson_is_obj(v)) continue;
            LinkTypeSpec s;
            s.kind.assign(yyjson_get_str(k), yyjson_get_len(k));
            s.directed = btk::core::json_bool(v, "directed").value_or(false);
            s.opens_u = btk::core::json_bool(v, "opens_u").value_or(true);
            s.opens_v = btk::core::json_bool(v, "opens_v").value_or(true);
            s.adds_lintel = btk::core::json_bool(v, "adds_lintel").value_or(false);
            s.creates_fan_hole = btk::core::json_bool(v, "creates_fan_hole").value_or(false);
            s.sets_can_fall = btk::core::json_bool(v, "sets_can_fall").value_or(false);
            s.is_open_passage = btk::core::json_bool(v, "is_open_passage").value_or(false);
            s.is_latch_bridge = btk::core::json_bool(v, "is_latch_bridge").value_or(false);
            s.free_ball_passable = btk::core::json_bool(v, "free_ball_passable").value_or(false);
            s.box_passable = btk::core::json_bool(v, "box_passable").value_or(false);
            s.requires_latch = btk::core::json_bool(v, "requires_latch").value_or(false);
            s.requires_pit = btk::core::json_bool(v, "requires_pit").value_or(false);
            s.edge_kind = std::string(btk::core::json_str(v, "edge_kind").value_or(s.kind));
            if (auto mod = btk::core::json_str(v, "module"); mod.has_value()) s.module = std::string(*mod);
            s.span = btk::core::json_num(v, "span");
            s.corridor_width = btk::core::json_num(v, "corridor_width");
            links_.emplace(s.kind, std::move(s));
        }
    }
    if (yyjson_val* chutes = yyjson_obj_get(root, "chutes"); chutes && yyjson_is_obj(chutes)) {
        std::size_t i, m;
        yyjson_val *k, *v;
        yyjson_obj_foreach(chutes, i, m, k, v) {
            if (!yyjson_is_obj(v)) continue;
            ChuteTypeSpec s;
            s.kind.assign(yyjson_get_str(k), yyjson_get_len(k));
            s.wall_thickness = btk::core::json_num(v, "wall_thickness").value_or(0.0);
            s.sh_along = btk::core::json_num(v, "sh_along").value_or(0.0);
            s.sh_far = btk::core::json_num(v, "sh_far").value_or(0.0);
            s.sh_cross = btk::core::json_num(v, "sh_cross").value_or(0.0);
            s.top_height = btk::core::json_num(v, "top_height").value_or(0.0);
            s.entity_kind = std::string(btk::core::json_str(v, "entity_kind").value_or(""));
            chutes_.emplace(s.kind, std::move(s));
        }
    }
}

const RoomCatalog& RoomCatalog::instance() {
    static const RoomCatalog kCat = []() {
        const auto text = btk::core::load_asset_text("specs/room_catalog.json");
        if (!text.has_value()) throw std::runtime_error("embedded asset specs/room_catalog.json not found");
        auto doc = btk::core::JsonDoc::parse(*text);
        return RoomCatalog(doc.root());
    }();
    return kCat;
}

std::vector<std::string> RoomCatalog::link_kinds() const {
    std::vector<std::string> out;
    out.reserve(links_.size());
    for (const auto& [k, _] : links_) out.push_back(k);
    return out;
}

std::vector<std::string> RoomCatalog::chute_kinds() const {
    std::vector<std::string> out;
    out.reserve(chutes_.size());
    for (const auto& [k, _] : chutes_) out.push_back(k);
    return out;
}

const LinkTypeSpec& RoomCatalog::require_link(std::string_view kind) const {
    auto it = links_.find(std::string(kind));
    if (it == links_.end()) throw std::invalid_argument("unknown room link kind: " + std::string(kind));
    return it->second;
}

const ChuteTypeSpec& RoomCatalog::require_chute(std::string_view kind) const {
    auto it = chutes_.find(std::string(kind));
    if (it == chutes_.end()) throw std::invalid_argument("unknown room chute kind: " + std::string(kind));
    return it->second;
}

} // namespace btk::rooms
