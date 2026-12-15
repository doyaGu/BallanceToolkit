#pragma once

#include "btk/core/nmo.hpp"
#include "btk/core/project.hpp"

#include <filesystem>
#include <set>
#include <string>

namespace btk::extract {

struct ReleasePackOptions {
    int compress = 9;
    bool optimize = true;
    bool check = true;
    bool strict = false;
    std::set<std::string> block_codes;
};

/// Packs a built level project directory into a release .nmo, running `check_level` and
/// `inspect_surfaces` before atomically publishing the output file.
btk::core::PackReleaseResult pack_release(
    const std::filesystem::path& folder,
    const std::filesystem::path& output,
    const btk::core::Nmo& nmo,
    const ReleasePackOptions& opts = {});

} // namespace btk::extract
