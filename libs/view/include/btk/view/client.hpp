#pragma once
#include "btk/core/types.hpp"
#include <filesystem>
#include <map>
#include <set>
#include <string>
#include <vector>

namespace btk::view {
struct ClientSamples {
    std::set<int> frames;
    std::vector<std::string> bodies;
};
struct ClientFrame {
    int number = 0, width = 0, height = 0;
    std::string material;
    core::Mat4d view{}, projection{}, ball{};
    std::map<std::string, core::Mat4d> bodies;
};
ClientSamples client_samples(const std::string& frames, const std::vector<std::string>& bodies);
std::vector<ClientFrame> read_client_frames(const ClientSamples& samples, const std::string& events);
size_t save_client_samples(const ClientSamples& samples, const std::string& events,
                           const std::filesystem::path& game, const std::filesystem::path& out,
                           const std::string& map_sha256);
} // namespace btk::view
