#pragma once

#include "btk/core/json_util.hpp"
#include "btk/core/libnmo_bridge.hpp"

#include <filesystem>
#include <memory>
#include <optional>
#include <string>
#include <string_view>
#include <vector>

namespace btk::core {

/// High-level nmo facade matching ballance.core.nmo.Nmo:
/// uses in-process LibNmoBridge when available and transparently falls back to CLI subprocesses.
class Nmo {
public:
    // Transport selected for branching control sessions only.
    bool fork_control = false;
    bool observe_energy = false; // Request the gameplay clock and score in control replies.

    explicit Nmo(
        const std::optional<std::string>& executable = std::nullopt,
        std::optional<bool> use_native = std::nullopt,
        const std::optional<std::filesystem::path>& library_path = std::nullopt);

    const std::string& executable() const noexcept { return executable_; }
    bool native_available() const;
    std::shared_ptr<LibNmoBridge> native_bridge() const;

    void invalidate(const std::optional<std::filesystem::path>& path = std::nullopt);

    /// Runs `nmo <args...>` synchronously and returns stdout (throws on non-zero exit).
    std::string run(const std::vector<std::string>& args) const;

    /// Runs `nmo -f json <args...>` and returns the parsed JSON root document.
    JsonDoc run_json(const std::vector<std::string>& args) const;

    JsonDoc script_view(const std::filesystem::path& path) const;
    JsonDoc script_graph(const std::filesystem::path& path, int64_t id) const;

    std::vector<NmoObjectSummary> object_list(const std::filesystem::path& path) const;
    std::vector<JsonDoc> objects(const std::filesystem::path& path, std::string_view class_name) const;
    std::map<std::string, std::vector<NmoObjectSummary>> groups(const std::filesystem::path& path) const;
    std::optional<NativeSceneGeometry> extract_scene_geometry(
        const std::filesystem::path& path,
        uint32_t flags = kSceneExtractIncludeHidden | kSceneExtractDeriveNormals) const;

private:
    std::string executable_;
    std::optional<bool> use_native_;
    std::optional<std::filesystem::path> explicit_library_;
    mutable bool native_checked_ = false;
    mutable std::shared_ptr<LibNmoBridge> native_;
};

} // namespace btk::core
