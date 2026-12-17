#pragma once

#include "btk/core/json_util.hpp"

#include <map>
#include <optional>
#include <set>
#include <string>
#include <string_view>
#include <vector>

namespace btk::rooms {

struct RoomGeometrySpec {
    double tile = 10.0;
    double wall_thickness = 1.0;
    double wall_height = 5.0;
    double floor_depth = 5.0;
    double lintel_bottom = 5.0;
    double lintel_top = 8.0;
    double box_size = 4.0;
    double pit_width = 5.0;
    double pit_depth = 5.0;
    double pit_well_len = 5.0;
    double pit_slot_len = 5.0;
    double deck_height = 10.0;
    double stopper_thickness = 1.0;
    double stopper_y_bottom = 0.0;
    double stopper_y_top = 5.0;
    std::vector<std::string> default_push_balls;
};

struct LinkTypeSpec {
    std::string kind;
    bool directed = false;
    bool opens_u = true;
    bool opens_v = true;
    bool adds_lintel = false;
    bool creates_fan_hole = false;
    bool sets_can_fall = false;
    bool is_open_passage = false;
    bool is_latch_bridge = false;
    bool free_ball_passable = false;
    bool box_passable = false;
    bool requires_latch = false;
    bool requires_pit = false;
    std::string edge_kind;
    std::optional<std::string> module;
    std::optional<double> span;
    std::optional<double> corridor_width;
};

struct ChuteTypeSpec {
    std::string kind;
    double wall_thickness = 0.0;
    double sh_along = 0.0;
    double sh_far = 0.0;
    double sh_cross = 0.0;
    double top_height = 0.0;
    std::string entity_kind;
};

class RoomCatalog {
public:
    static const RoomCatalog& instance();
    explicit RoomCatalog(yyjson_val* root);

    const RoomGeometrySpec& geometry() const noexcept { return geometry_; }
    const std::map<std::string, LinkTypeSpec>& links() const noexcept { return links_; }
    const std::map<std::string, ChuteTypeSpec>& chutes() const noexcept { return chutes_; }

    std::vector<std::string> link_kinds() const;
    std::vector<std::string> chute_kinds() const;

    const LinkTypeSpec& require_link(std::string_view kind) const;
    const ChuteTypeSpec& require_chute(std::string_view kind) const;

private:
    RoomGeometrySpec geometry_;
    std::map<std::string, LinkTypeSpec> links_;
    std::map<std::string, ChuteTypeSpec> chutes_;
};

} // namespace btk::rooms
