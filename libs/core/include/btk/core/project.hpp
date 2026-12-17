#pragma once

#include "btk/core/json_util.hpp"
#include "btk/core/nmo.hpp"

#include <cstdint>
#include <filesystem>
#include <functional>
#include <map>
#include <optional>
#include <set>
#include <string>
#include <string_view>
#include <vector>

namespace btk::core {

inline constexpr std::string_view kBuildRecordFile = "build_info.json";
inline constexpr std::string_view kRouteSnapshotFile = "route.json";

/// Computes lowercase hex SHA-256 digest of raw bytes (FIPS 180-4).
std::string sha256_bytes(const void* data, std::size_t len);
std::string sha256_text(std::string_view text);
std::string sha256_file(const std::filesystem::path& path);

/// Computes deterministic SHA-256 of canonical sorted-key compact JSON.
std::string canonical_json_sha256(yyjson_val* val);

/// Atomically writes `content` to `path` via sibling temp file + rename.
void write_text_atomic(const std::filesystem::path& path, std::string_view content);

/// Lists all project input files declared by `manifest.json` and known side files.
std::vector<std::string> project_inputs(const std::filesystem::path& folder);

struct ProjectInspection {
    std::string status; // "passed" | "failed" | "unavailable"
    std::vector<std::string> missing;
    std::vector<std::string> changed;
    std::string build_id;
    std::string reason;
    std::string route_sha256;
    bool native_assets = false;
    std::vector<std::string> warnings;
};

/// Records `route.json` snapshot and `build_info.json` with SHA-256 input hashes.
void record_project_build(
    const std::filesystem::path& folder,
    std::string_view route_json_text,
    const std::vector<std::string>& warnings,
    bool native_assets);

/// Inspects a built project directory against its `build_info.json` hashes.
ProjectInspection inspect_project(const std::filesystem::path& folder);

struct CheckFinding {
    std::string severity; // "error" | "warning" | "info"
    std::string code;
    std::string message;
};

struct CheckSummary {
    int errors = 0;
    int warnings = 0;
    int notes = 0;
    std::vector<CheckFinding> findings;
};

struct PackReleaseOptions {
    int compress = 9;
    bool optimize = false;
    bool strict = false;
    std::set<std::string> block_codes;
    std::function<CheckSummary(const std::filesystem::path&, const Nmo&)> checker;
};

struct PackReleaseResult {
    std::filesystem::path output;
    std::string nmo_sha256;
    std::string build_id;
    std::size_t size_bytes = 0;
    int compress = 9;
    bool optimized = false;
    bool checked = false;
    int errors = 0;
    int warnings = 0;
    int notes = 0;
    std::vector<CheckFinding> findings;

    std::string to_json(bool pretty = true) const;
};

/// Packs a built project folder into a validated, optionally optimized/compressed .nmo atomically.
PackReleaseResult pack_project_release(
    const std::filesystem::path& folder,
    const std::filesystem::path& output,
    const Nmo& nmo,
    const PackReleaseOptions& opts = {});

} // namespace btk::core
