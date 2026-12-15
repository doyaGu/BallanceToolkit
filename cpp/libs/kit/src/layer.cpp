#include "btk/kit/layer.hpp"
#include "btk/core/version.hpp"

namespace btk::kit {
std::string_view layer_name() noexcept {
    (void)btk::core::kLayerName;
    return "kit";
}
} // namespace btk::kit
