#include "btk/route/specs.hpp"

#include "btk/core/embedded_assets.hpp"

#include <stdexcept>

namespace btk::route {

PieceCatalog::PieceCatalog(yyjson_val* root) {
    if (!root || !yyjson_is_obj(root)) {
        throw std::runtime_error("piece_catalog.json root must be an object");
    }
    yyjson_val* pieces = yyjson_obj_get(root, "pieces");
    if (!pieces || !yyjson_is_obj(pieces)) {
        throw std::runtime_error("piece_catalog.json missing 'pieces' object");
    }
    std::size_t idx, max;
    yyjson_val *key, *entry;
    yyjson_obj_foreach(pieces, idx, max, key, entry) {
        if (!yyjson_is_obj(entry)) continue;
        PieceSpec spec;
        spec.kind.assign(yyjson_get_str(key), yyjson_get_len(key));
        spec.category = std::string(btk::core::json_str(entry, "category").value_or(""));
        spec.geometry_editable = btk::core::json_bool(entry, "geometry_editable").value_or(false);
        if (yyjson_val* ef = yyjson_obj_get(entry, "editable_fields"); ef && yyjson_is_arr(ef)) {
            std::size_t fi, fm;
            yyjson_val* fv;
            yyjson_arr_foreach(ef, fi, fm, fv) {
                if (yyjson_is_str(fv)) spec.editable_fields.emplace(yyjson_get_str(fv), yyjson_get_len(fv));
            }
        }
        if (yyjson_val* da = yyjson_obj_get(entry, "disambiguate_when_absent"); da && yyjson_is_arr(da)) {
            std::size_t di, dm;
            yyjson_val* dv;
            yyjson_arr_foreach(da, di, dm, dv) {
                if (yyjson_is_str(dv)) spec.disambiguate_when_absent.emplace_back(yyjson_get_str(dv), yyjson_get_len(dv));
            }
        }
        spec.arbitrary_heading = btk::core::json_bool(entry, "arbitrary_heading").value_or(false);
        spec.snappable = btk::core::json_bool(entry, "snappable").value_or(false);
        spec.rail_entry = btk::core::json_bool(entry, "rail_entry").value_or(false);
        spec.flown = btk::core::json_bool(entry, "flown").value_or(false);
        spec.grid_slope = btk::core::json_bool(entry, "grid_slope").value_or(false);
        spec.self_clash_curve = btk::core::json_bool(entry, "self_clash_curve").value_or(false);
        spec.legal_drop_corridor = btk::core::json_bool(entry, "legal_drop_corridor").value_or(false);
        if (auto pc = btk::core::json_str(entry, "port_connect"); pc.has_value()) {
            spec.port_connect = std::string(*pc);
        }
        spec.mirror = std::string(btk::core::json_str(entry, "mirror").value_or("standard"));
        spec.witness_terminal_fraction = btk::core::json_num(entry, "witness_terminal_fraction").value_or(0.75);
        spec.witness_is_gate = btk::core::json_bool(entry, "witness_is_gate").value_or(false);
        specs_.emplace(spec.kind, std::move(spec));
    }

    if (yyjson_val* ex = yyjson_obj_get(root, "extra_legal_drop_corridor_whats"); ex && yyjson_is_arr(ex)) {
        std::size_t i, m;
        yyjson_val* v;
        yyjson_arr_foreach(ex, i, m, v) {
            if (yyjson_is_str(v)) extra_legal_drop_corridor_whats_.emplace(yyjson_get_str(v), yyjson_get_len(v));
        }
    }
    if (yyjson_val* sm = yyjson_obj_get(root, "standard_mirror_side_fields"); sm && yyjson_is_arr(sm)) {
        std::size_t i, m;
        yyjson_val* v;
        yyjson_arr_foreach(sm, i, m, v) {
            if (yyjson_is_str(v)) standard_mirror_side_fields_.emplace_back(yyjson_get_str(v), yyjson_get_len(v));
        }
    }
}

const PieceCatalog& PieceCatalog::instance() {
    static const PieceCatalog kCatalog = []() {
        const auto text = btk::core::load_asset_text("specs/piece_catalog.json");
        if (!text.has_value()) {
            throw std::runtime_error("embedded asset specs/piece_catalog.json not found");
        }
        auto doc = btk::core::JsonDoc::parse(*text);
        return PieceCatalog(doc.root());
    }();
    return kCatalog;
}

const PieceSpec* PieceCatalog::get(std::string_view kind) const noexcept {
    auto it = specs_.find(std::string(kind));
    return (it == specs_.end()) ? nullptr : &it->second;
}

const PieceSpec& PieceCatalog::require(std::string_view kind) const {
    if (const auto* s = get(kind)) return *s;
    throw std::invalid_argument("unknown route piece kind: " + std::string(kind));
}

std::vector<std::string> PieceCatalog::all_kinds() const {
    std::vector<std::string> out;
    out.reserve(specs_.size());
    for (const auto& [k, _] : specs_) out.push_back(k);
    return out;
}

std::vector<std::string> PieceCatalog::categories() const {
    std::set<std::string> cats;
    for (const auto& [_, s] : specs_) cats.insert(s.category);
    return {cats.begin(), cats.end()};
}

std::vector<std::string> PieceCatalog::piece_kinds(yyjson_val* piece_obj) const {
    std::vector<std::string> found;
    if (!piece_obj || !yyjson_is_obj(piece_obj)) return found;
    for (const auto& [key, spec] : specs_) {
        if (!yyjson_obj_get(piece_obj, key.c_str())) continue;
        bool disambig = false;
        for (const auto& other : spec.disambiguate_when_absent) {
            if (yyjson_obj_get(piece_obj, other.c_str())) {
                disambig = true;
                break;
            }
        }
        if (!disambig) found.push_back(key);
    }
    return found;
}

std::optional<std::string> PieceCatalog::piece_kind(yyjson_val* piece_obj) const {
    if (!piece_obj || !yyjson_is_obj(piece_obj)) return std::nullopt;
    if (yyjson_obj_get(piece_obj, "resource")) return std::string("resource");
    auto found = piece_kinds(piece_obj);
    return (found.size() == 1) ? std::optional<std::string>(std::move(found[0])) : std::nullopt;
}

bool PieceCatalog::is_witness_gate(std::string_view what) const noexcept {
    if (what.starts_with("P_Modul_")) return true;
    const auto* s = get(what);
    return s && s->witness_is_gate;
}

double PieceCatalog::witness_terminal_fraction(std::string_view what) const noexcept {
    const auto* s = get(what);
    return s ? s->witness_terminal_fraction : 0.75;
}

} // namespace btk::route
