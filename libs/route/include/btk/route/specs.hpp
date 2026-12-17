#pragma once

#include "btk/core/json_util.hpp"

#include <map>
#include <optional>
#include <set>
#include <string>
#include <string_view>
#include <vector>

namespace btk::route {

struct PieceSpec {
    std::string kind;
    std::string category;
    bool geometry_editable = false;
    std::set<std::string> editable_fields;
    std::vector<std::string> disambiguate_when_absent;
    bool arbitrary_heading = false;
    bool snappable = false;
    bool rail_entry = false;
    bool flown = false;
    bool grid_slope = false;
    bool self_clash_curve = false;
    bool legal_drop_corridor = false;
    std::optional<std::string> port_connect;
    std::string mirror = "standard";
    double witness_terminal_fraction = 0.75;
    bool witness_is_gate = false;
};

class PieceCatalog {
public:
    static const PieceCatalog& instance();

    explicit PieceCatalog(yyjson_val* root);

    const std::map<std::string, PieceSpec>& specs() const noexcept { return specs_; }
    const PieceSpec* get(std::string_view kind) const noexcept;
    const PieceSpec& require(std::string_view kind) const;

    std::vector<std::string> all_kinds() const;
    std::vector<std::string> categories() const;
    std::vector<std::string> piece_kinds(yyjson_val* piece_obj) const;
    std::optional<std::string> piece_kind(yyjson_val* piece_obj) const;

    bool is_witness_gate(std::string_view what) const noexcept;
    double witness_terminal_fraction(std::string_view what) const noexcept;

    const std::set<std::string>& extra_legal_drop_corridor_whats() const noexcept {
        return extra_legal_drop_corridor_whats_;
    }
    const std::vector<std::string>& standard_mirror_side_fields() const noexcept {
        return standard_mirror_side_fields_;
    }

private:
    std::map<std::string, PieceSpec> specs_;
    std::set<std::string> extra_legal_drop_corridor_whats_;
    std::vector<std::string> standard_mirror_side_fields_;
};

} // namespace btk::route
