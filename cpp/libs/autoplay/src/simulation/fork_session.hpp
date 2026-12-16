#pragma once

#include "btk/core/process.hpp"

#include <memory>
#include <string>
#include <string_view>
#include <unordered_map>

namespace btk::autoplay {

// Adapt the original POSIX control protocol to SimPool's single-worker operations.
class ForkSession {
public:
    std::string exchange(btk::core::PipeProcess& root, std::string_view payload,
                         std::string_view op, int64_t id);
private:
    struct Node;
    std::unordered_map<int64_t, std::shared_ptr<Node>> nodes_;
    std::string initial_;
};

}  // namespace btk::autoplay
