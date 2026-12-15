#include "btk/game/layer.hpp"
#include "btk/core/version.hpp"

namespace btk::game {
std::string_view layer_name() noexcept {
    (void)btk::core::kLayerName;
    return "game";
}
} // namespace btk::game
