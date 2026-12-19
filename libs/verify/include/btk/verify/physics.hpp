#pragma once
#include "btk/core/nmo.hpp"
#include "btk/core/types.hpp"
#include <filesystem>
#include <optional>
#include <istream>
#include <string>
#include <vector>

namespace btk::verify {
struct Signal {
    int frame;
    std::string name, recipient;
};
struct Playback {
    int frames = 0;
    std::vector<Signal> signals;
};
struct PhysicsReport {
    std::string status, json;
    std::filesystem::path path;
};

struct Approach {
    double frame, gap;
};
std::optional<Approach> closest_approach(std::istream& csv, const std::string& a, const std::string& b,
                                         int first, int last, double radii);
Playback read_playback(std::istream& log);
PhysicsReport run_physics(const std::filesystem::path& level, const std::filesystem::path& suite,
                          const std::filesystem::path& out, const core::Nmo& nmo,
                          const std::filesystem::path& game);
} // namespace btk::verify
