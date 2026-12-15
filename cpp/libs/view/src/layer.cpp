#include "btk/view/layer.hpp"
#include "btk/core/version.hpp"
#include "btk/extract/layer.hpp"
#include "btk/game/layer.hpp"

namespace btk::view {
std::string_view layer_name() noexcept {
    (void)btk::core::kLayerName;
    (void)btk::game::layer_name();
    (void)btk::extract::layer_name();
    return "view";
}
} // namespace btk::view
