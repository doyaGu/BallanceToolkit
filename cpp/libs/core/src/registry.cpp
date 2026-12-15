#include "btk/core/registry.hpp"
#include "btk/core/embedded_assets.hpp"

#include <stdexcept>
#include <string>

namespace btk::core {

JsonDoc load_spec(std::string_view spec_name) {
    std::string logical = "specs/";
    logical.append(spec_name);
    if (!logical.ends_with(".json")) {
        logical.append(".json");
    }
    auto text = load_asset_text(logical);
    if (!text.has_value()) {
        throw std::runtime_error("Spec not found: " + logical);
    }
    return JsonDoc::parse(*text);
}

JsonDoc load_data_catalog(std::string_view catalog_name) {
    std::string logical = "data/";
    logical.append(catalog_name);
    if (!logical.ends_with(".json")) {
        logical.append(".json");
    }
    auto text = load_asset_text(logical);
    if (!text.has_value()) {
        throw std::runtime_error("Data catalog not found: " + logical);
    }
    return JsonDoc::parse(*text);
}

} // namespace btk::core
