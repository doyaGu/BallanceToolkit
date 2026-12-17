#include "btk/verify/layer.hpp"
#include "btk/autoplay/layer.hpp"
#include "btk/core/version.hpp"
#include "btk/extract/layer.hpp"
#include "btk/game/layer.hpp"
#include "btk/route/layer.hpp"
#include "btk/runtime/layer.hpp"

namespace btk::verify {
std::string_view layer_name() noexcept {
    (void)btk::core::kLayerName;
    (void)btk::game::layer_name();
    (void)btk::runtime::layer_name();
    (void)btk::extract::layer_name();
    (void)btk::route::layer_name();
    (void)btk::autoplay::layer_name();
    return "verify";
}
} // namespace btk::verify
