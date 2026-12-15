#include "btk/plan/layer.hpp"
#include "btk/core/version.hpp"
#include "btk/game/layer.hpp"
#include "btk/kit/layer.hpp"
#include "btk/route/layer.hpp"

namespace btk::plan {
std::string_view layer_name() noexcept {
    (void)btk::core::kLayerName;
    (void)btk::game::layer_name();
    (void)btk::kit::layer_name();
    (void)btk::route::layer_name();
    return "plan";
}
} // namespace btk::plan
