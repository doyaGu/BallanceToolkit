#include "btk/route/layer.hpp"
#include "btk/core/version.hpp"
#include "btk/extract/layer.hpp"
#include "btk/game/layer.hpp"
#include "btk/kit/layer.hpp"

namespace btk::route {
std::string_view layer_name() noexcept {
    (void)btk::core::kLayerName;
    (void)btk::game::layer_name();
    (void)btk::kit::layer_name();
    (void)btk::extract::layer_name();
    return "route";
}
} // namespace btk::route
