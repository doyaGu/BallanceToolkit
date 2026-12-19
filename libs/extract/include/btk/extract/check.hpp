#pragma once

#include "btk/core/nmo.hpp"
#include "btk/core/project.hpp"

#include <filesystem>
#include <string>
#include <vector>

namespace btk::extract {

struct LevelCheckReport {
    std::vector<btk::core::CheckFinding> items;
    struct ShadowObject {
        std::string name;
        std::string mesh_sha256;
        std::string world_sha256;
    };
    struct ShadowPair { ShadowObject upper, lower; };
    std::vector<ShadowObject> overlaps;
    std::vector<ShadowPair> bleeds;

    void add(std::string severity, std::string code, std::string message) {
        items.push_back(btk::core::CheckFinding{std::move(severity), std::move(code), std::move(message)});
    }
    int count(std::string_view severity) const noexcept {
        int n = 0;
        for (const auto& i : items) if (i.severity == severity) ++n;
        return n;
    }
    btk::core::CheckSummary to_summary() const {
        return btk::core::CheckSummary{count("error"), count("warning"), count("info"), items};
    }
    std::string to_json(const std::filesystem::path& level, bool pretty = true) const;
};

/// Returns all 13 registered rule names in `LEVEL_CHECK_RULES` execution order.
std::vector<std::string> level_check_rule_names();

/// Runs all 13 `LEVEL_CHECK_RULES` against `level` matching `ballance.extract.check.check`.
LevelCheckReport check_level(
    const std::filesystem::path& level,
    const btk::core::Nmo& nmo);

} // namespace btk::extract
