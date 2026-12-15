#include "btk/autoplay/layer.hpp"
#include "btk/core/version.hpp"
#include "btk/extract/layer.hpp"
#include "btk/game/layer.hpp"
#include "btk/kit/layer.hpp"
#include "btk/runtime/layer.hpp"

namespace btk::autoplay {
std::string_view layer_name() noexcept {
    (void)btk::core::kLayerName;
    (void)btk::game::layer_name();
    (void)btk::kit::layer_name();
    (void)btk::runtime::layer_name();
    (void)btk::extract::layer_name();
    return "autoplay";
}
} // namespace btk::autoplay
