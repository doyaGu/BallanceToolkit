#include "btk/extract/layer.hpp"
#include "btk/core/version.hpp"
#include "btk/game/layer.hpp"

namespace btk::extract {
std::string_view layer_name() noexcept {
    (void)btk::core::kLayerName;
    (void)btk::game::layer_name();
    return "extract";
}
} // namespace btk::extract
