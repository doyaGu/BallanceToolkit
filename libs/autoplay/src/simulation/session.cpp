#include "btk/autoplay/session.hpp"
#include <stdexcept>

namespace btk::autoplay {
TasSession::TasSession(const std::shared_ptr<PoolSim>& start) {
    if (!start || start->closed() || start->waiting() || start->state().frame < 1 || start->state().keys ||
        start->state().ball.empty())
        throw std::invalid_argument("expected settled neutral opening");
    first_ = start->state().frame;
    live_ = {start->fork(), std::make_shared<std::string>(1, char(0))};
}
void TasSession::step(int frames, int mask) {
    if (frames < 1 || frames > runtime::kMostFrames || mask < 0 || mask > 15 ||
        state().frame > 2000000 - frames || state().finished)
        throw std::invalid_argument("invalid TAS step");
    auto next = live_.sim->fork();
    const int elapsed = next->step(frames, mask).frame - state().frame;
    // A checkpoint can end a command before its requested number of ticks.
    if (elapsed <= 0 || elapsed > frames) throw std::runtime_error("unexpected step length");
    if (live_.keys.use_count() != 1) live_.keys = std::make_shared<std::string>(*live_.keys);
    live_.keys->append(elapsed, char(mask));
    live_.sim = std::move(next);
}
void TasSession::save(const std::string& name) {
    if (name.empty()) throw std::invalid_argument("empty TAS slot");
    if (slots_.contains(name)) throw std::invalid_argument("slot exists, drop it before saving");
    slots_.emplace(name, live_.clone());
}
void TasSession::load(const std::string& name) {
    auto it = slots_.find(name);
    if (it == slots_.end()) throw std::invalid_argument("unknown TAS slot");
    live_ = it->second.clone();
}
void TasSession::drop(const std::string& name) {
    if (!slots_.erase(name)) throw std::invalid_argument("unknown TAS slot");
}
} // namespace btk::autoplay
