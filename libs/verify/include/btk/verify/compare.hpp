#pragma once

#include "btk/core/nmo.hpp"
#include "btk/core/types.hpp"
#include "btk/extract/scene.hpp"

#include <filesystem>
#include <map>
#include <set>
#include <string>
#include <vector>

namespace btk::verify {

struct ObjectSnapshot {
    std::string name;
    bool visible = true;
    btk::core::Vec3d position{};
    std::set<std::string> groups;
    std::size_t triangle_count = 0;
    std::string geometry_sha256;
    std::string surface_sha256;
};

struct SceneSnapshot {
    std::string source;
    std::map<std::string, ObjectSnapshot> objects;
};

struct ObjectDiff {
    std::string name;
    double position_diff = 0.0;
    bool visibility_changed = false;
    bool groups_changed = false;
    bool geometry_changed = false;
    bool surface_changed = false;
};

using ScriptFields = std::map<std::string, std::string>;
using ScriptSnapshot = std::map<std::string, ScriptFields>;

// Normalize one script graph and its decoded input/message views by owner and slot.
ScriptFields script_fields(yyjson_val* graph, yyjson_val* views);

struct SemanticChange {
    std::string scope, name, field, before, after;
};

struct CompareReport {
    std::vector<SemanticChange> semantic_changes;
    std::string scripts_unchecked = "no packed script data";
    std::string arrays_unchecked = "no packed array data";
    bool objects_identical = true;
    bool identical = true;
    std::vector<std::string> only_in_a;
    std::vector<std::string> only_in_b;
    std::vector<ObjectDiff> modified;

    std::string to_json(bool pretty = true) const;
};

SceneSnapshot snapshot_scene(
    const std::vector<btk::extract::SceneObject>& scene,
    std::string source_label = "");

CompareReport compare_snapshots(
    const SceneSnapshot& a,
    const SceneSnapshot& b,
    double pos_tol = 1e-4);

void compare_scripts(CompareReport& report, const ScriptSnapshot& a, const ScriptSnapshot& b);
void compare_script_files(CompareReport& report, const btk::core::Nmo& nmo,
                          const std::filesystem::path& a, const std::filesystem::path& b);

CompareReport compare_nmo_files(
    const btk::core::Nmo& nmo,
    const std::filesystem::path& path_a,
    const std::filesystem::path& path_b,
    double pos_tol = 1e-4);

/// Human-friendly change summary matching `ballance.studio.describe_changes` / `change_lines`
/// (pairs uniquely matched removed+added objects sharing groups & position <= 1e-3u as renames).
struct HumanChange {
    std::string verb; // added, removed, renamed, moved, turned, reshaped, shown, hidden, regrouped
    std::string name;
    std::string detail;
};

std::vector<HumanChange> describe_changes(
    const SceneSnapshot& a,
    const SceneSnapshot& b,
    const CompareReport& rep);

std::vector<std::string> format_change_lines(
    const std::vector<HumanChange>& changes,
    std::size_t max_objects = 60);

} // namespace btk::verify
