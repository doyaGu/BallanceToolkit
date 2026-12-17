#include "btk/autoplay/beam_policy.hpp"
#include "btk/autoplay/pool.hpp"
#include "btk/autoplay/seek.hpp"
#include "btk/core/nmo.hpp"

#include <algorithm>
#include <array>
#include <chrono>
#include <cstdint>
#include <filesystem>
#include <iostream>
#include <random>
#include <stdexcept>
#include <string>
#include <string_view>
#include <tuple>
#include <unordered_map>
#include <vector>

namespace {
using namespace btk::autoplay;

template<class Run>
void measure(std::string_view name, int count, Run run) {
    using Clock = std::chrono::steady_clock;
    const auto expected = run();
    std::array<double, 9> times{};
    for (auto& ns : times) {
        const auto start = Clock::now();
        auto result = run();
        ns = std::chrono::duration<double, std::nano>(Clock::now() - start).count() / count;
        if (result != expected) throw std::runtime_error("unstable benchmark output");
    }
    std::sort(times.begin(), times.end());
    std::cout << name << " median_ns=" << times[times.size() / 2] << " checksum=" << expected << '\n';
}

void beam(int width) {
    // Nine key masks per branch. Vary the leaders and offsets across calls.
    std::mt19937 rng(204);
    std::array<std::vector<BeamChoice>, 128> inputs;
    for (auto& batch : inputs) {
        for (int branch = 0; branch < width; ++branch) {
            for (int key = 0; key < 9; ++key) {
                BeamChoice c;
                c.branch_idx = branch;
                c.key_mask = key;
                c.score.primary = double(rng() % 100) / 10;
                c.offset = double(rng() % 50) / 10;
                c.probe.at.x = double(rng() % 100) / 10;
                batch.push_back(c);
            }
        }
    }
    constexpr int count = 8192;
    measure("beam-" + std::to_string(width), count, [&] {
        uint64_t checksum = 0;
        for (int i = 0; i < count; ++i) {
            for (const auto& [parent, key, probe] : pick_beam_candidates(inputs[i % inputs.size()], width))
                checksum = checksum * 31 + 9 * parent + key;
        }
        return checksum;
    });
}

void state_index(bool moved) {
    std::vector<StateKey> keys(8192);
    for (int i = 0; auto& key : keys) {
        key.cx = i++;
        if (moved) {
            key.moved.entries.push_back({3, MovedEntry::Tag::Pos, {key.cx, 0, 0}});
            key.moved.finalize();
            key.phase.emplace_back(1, 2);
        }
    }
    measure(moved ? "state-moved" : "state-plain", 2 * static_cast<int>(keys.size()), [&] {
        std::unordered_map<StateKey, std::size_t, StateKeyHash> index;
        for (std::size_t i = 0; i < keys.size(); ++i) index.emplace(keys[i], i);
        std::size_t checksum = 0;
        for (const auto& key : keys) checksum += index.at(key);
        return checksum;
    });
}

void branches(const std::filesystem::path& game, const std::filesystem::path& work) {
    auto root = PoolSim::start(btk::core::Nmo{}, game, game / "3D Entities" / "Level" / "Level_01.NMO",
                               work, 1, "Wood", 1);
    root->fork()->close(); // Establish the checkpoint before timing local branch ownership.
    constexpr int count = 8192;
    measure("fork-close", count, [&] {
        std::size_t checksum = 0;
        for (int i = 0; i < count; ++i) {
            auto child = root->fork();
            checksum += child->state().frame;
            child->close();
        }
        if (root->pool()->live_branches() != 1) throw std::runtime_error("branch leak");
        return checksum;
    });
    root->close();
}
} // namespace

int main(int argc, char** argv) {
    if (argc != 1 && argc != 3) {
        std::cerr << "Usage: btk-bench-autoplay [GAME_DIR WORK_DIR]\n";
        return 2;
    }
    try {
        beam(1);
        beam(2);
        beam(4);
        state_index(false);
        state_index(true);
        if (argc == 3) branches(argv[1], argv[2]);
    } catch (const std::exception& e) {
        std::cerr << e.what() << '\n';
        return 1;
    }
}
