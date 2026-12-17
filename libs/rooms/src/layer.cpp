#include "btk/rooms/layer.hpp"
#include "btk/core/version.hpp"
#include "btk/extract/layer.hpp"
#include "btk/game/layer.hpp"
#include "btk/kit/layer.hpp"
#include "btk/route/layer.hpp"

namespace btk::rooms {
std::string_view layer_name() noexcept {
    (void)btk::core::kLayerName;
    (void)btk::game::layer_name();
    (void)btk::kit::layer_name();
    (void)btk::extract::layer_name();
    (void)btk::route::layer_name();
    return "rooms";
}
} // namespace btk::rooms
