#pragma once
#include "btk/autoplay/pool.hpp"
#include <map>
#include <memory>
#include <string>

namespace btk::autoplay {
/// Named slots pin immutable nodes in one live IVP pool. The key history
/// travels with the node so edits cannot change a saved movie prefix.
class TasSession {
  public:
    explicit TasSession(const std::shared_ptr<PoolSim>& start);
    const runtime::State& state() const { return live_.sim->state(); }
    int first() const { return first_; }
    const std::string& keys() const { return *live_.keys; }
    void step(int frames, int mask);
    // Retain the best safe path through an ordered beam of legal direction masks.
    // Return the number of simulated edges. Failures leave the live branch unchanged.
    int search(core::Vec3d target, int hold, int depth, int width);
    void save(const std::string& name);
    void load(const std::string& name);
    void drop(const std::string& name);
    size_t slots() const { return slots_.size(); }

  private:
    struct Branch {
        std::shared_ptr<PoolSim> sim;
        std::shared_ptr<std::string> keys;
        Branch clone() const { return {sim->fork(), keys}; }
    };
    int first_;
    Branch live_;
    std::map<std::string, Branch> slots_;
};
} // namespace btk::autoplay
