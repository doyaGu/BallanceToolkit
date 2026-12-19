#pragma once
#include <filesystem>
#include <string>
#include <vector>
#include "btk/verify/traces.hpp"
namespace btk::verify {
struct ClientPlayback {
    int first = 0, last = 0, checkpoints = 0, edited = 0;
    bool recording = false, full = false;
    bool sparse = false;
    std::vector<int> samples;
    std::string tape, map_digest;
    std::vector<TraceRow> reference;
};
ClientPlayback prepare_playback(const std::filesystem::path& run, const std::string& digest, int until = 0,
                                const std::vector<std::string>& edits = {}, int record = 0);
std::string input_movie(const ClientPlayback& tape, const std::string& masks);
/// Little-endian horizontal targets for a separate assisted recording pass.
std::string recording_targets(const ClientPlayback& tape, const std::filesystem::path& capture);
int compare_motion(const std::filesystem::path& reference, const std::filesystem::path& actual, int first,
                   int last);
struct ClientEvidence {
    int last = 0, rendered = 0, observed = 0, drift = 0, wrong = 0, checkpoints = 0;
    bool finish = false, fell = false, complete = false, synced = false;
};
ClientEvidence check_playback(const ClientPlayback& tape, const std::string& events,
                              const std::string& masks, const std::filesystem::path& motion);
} // namespace btk::verify
