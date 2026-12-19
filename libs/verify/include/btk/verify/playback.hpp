#pragma once
#include <filesystem>
#include <string>
namespace btk::verify {
struct ClientPlayback {
    int first = 0, last = 0, rows = 0, checkpoints = 0;
    bool poses = false;
    std::string tape, map_digest;
};
ClientPlayback prepare_playback(const std::filesystem::path& run, const std::string& digest, bool poses);
struct ClientEvidence {
    int last = 0, rendered = 0, observed = 0, drift = 0, wrong = 0, checkpoints = 0;
    bool finish = false, fell = false, complete = false;
};
ClientEvidence check_playback(const ClientPlayback& tape, const std::string& events);
} // namespace btk::verify
