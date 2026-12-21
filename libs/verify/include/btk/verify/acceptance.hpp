#pragma once

#include "btk/core/nmo.hpp"
#include "btk/extract/scene.hpp"
#include "btk/verify/playtest.hpp"
#include "btk/verify/shadow_render.hpp"
#include "btk/verify/topology.hpp"
#include "btk/verify/traces.hpp"

#include <filesystem>
#include <map>
#include <optional>
#include <string>
#include <vector>

namespace btk::verify {

struct FrameDefectSpan {
    std::string kind;
    int start_frame = 0;
    int end_frame = 0;
    std::string object;
    double peak_value = 0.0;
};

struct FramePhysicsOptions {
    double ball_radius = 2.0;
    double max_penetration = 0.35;
    double max_frame_step = 5.0;
    bool check_rails = false;
    std::optional<std::filesystem::path> motion_csv;
};

struct FramePhysicsReport {
    std::string status = "passed"; // "passed" | "failed"
    int frames_checked = 0;
    int non_finite_frames = 0;
    int frame_gaps = 0;
    int teleport_frames = 0;
    int penetration_frames = 0;
    double max_frame_step_observed = 0.0;
    double max_penetration_depth = 0.0;
    int worst_penetration_frame = -1;
    std::string worst_penetration_object;
    std::string dynamic_penetration_status = "skipped";
    double dynamic_peak_depth = 0.0;
    std::vector<FrameDefectSpan> defect_spans;
    std::vector<std::string> findings;

    std::string to_json(bool pretty = true) const;
};

/// Inspects every frame of a trajectory for continuity, velocity spikes, and static/dynamic penetration.
FramePhysicsReport inspect_frame_physics(
    const std::vector<extract::SceneObject>& scene,
    const std::vector<TraceRow>& rows,
    const FramePhysicsOptions& opts = {});

struct FrameShadowOptions {
    double ball_radius = 2.0;
    double receiver_height_tol = 0.55;
    double vertical_gap = 2.5;
    double ball_height = 2.0;
};

struct FrameShadowReport {
    std::string status = "passed"; // "passed" | "failed"
    std::string evidence = "frame_trace_geometry";
    int grounded_frames = 0;
    int airborne_frames = 0;
    int covered_frames = 0;
    int missing_receiver_frames = 0;
    int overlap_frames = 0;
    int bleed_frames = 0;
    double coverage_ratio = 1.0;
    std::map<std::string, int> receivers_hit;
    std::vector<FrameDefectSpan> defect_spans;
    std::vector<std::string> findings;

    std::string to_json(bool pretty = true) const;
};

/// Verifies frame-by-frame shadow receiver presence, intra-mesh overlap, and cross-mesh bleed along a trace.
FrameShadowReport inspect_frame_shadows(
    const std::vector<extract::SceneObject>& scene,
    const std::vector<TraceRow>& rows,
    const FrameShadowOptions& opts = {});

struct BranchTraceInput {
    std::string id;
    std::string runtime = "libnmo"; // "libnmo" | "native_client"
    std::vector<TraceRow> rows;
    bool finished = true;
    int falls = 0;
    std::string map_sha256;
    std::optional<std::filesystem::path> motion_csv;
};

struct BranchProof {
    std::string branch_id;
    bool covered = false;
    std::string trace_id;
    std::string runtime;
    std::vector<int> waypoint_frames;
};

struct TraceAcceptanceSummary {
    std::string id;
    std::string runtime;
    int frames = 0;
    bool finished = false;
    int falls = 0;
    FramePhysicsReport physics;
    FrameShadowReport shadows;
};

struct BranchCoverageOptions {
    bool require_finish = false;
    double ball_radius = 2.0;
    FramePhysicsOptions physics_opts;
    FrameShadowOptions shadow_opts;
};

struct BranchCoverageReport {
    std::string status = "passed"; // "passed" | "failed"
    std::string original_client_alignment = "unverified";
    int branches_total = 0;
    int branches_covered = 0;
    bool all_covered = true;
    bool physics_passed = true;
    bool shadows_passed = true;
    std::vector<std::string> uncovered_branches;
    std::vector<BranchProof> proofs;
    std::vector<TraceAcceptanceSummary> traces;
    std::vector<std::string> findings;

    std::string to_json(bool pretty = true) const;
};

/// Verifies full branch coverage and combined frame-by-frame physics & shadow acceptance across played traces.
BranchCoverageReport verify_branch_coverage(
    const std::vector<extract::SceneObject>& scene,
    const std::vector<TopologyBranchSpec>& branches,
    const std::vector<BranchTraceInput>& traces,
    const BranchCoverageOptions& opts = {});

struct AcceptanceSuiteOptions {
    btk::core::Nmo nmo;
    std::optional<std::filesystem::path> game;
    std::optional<std::filesystem::path> out_dir;
    std::vector<TopologyBranchSpec> branches;
    std::vector<TraceArea> areas;
    std::vector<BranchTraceInput> traces;
    bool run_play = false;
    int sector = 1;
    int workers = 2;
    int tries = 600;
    bool quick = true;
    bool strict = false;
    double cell_size = 10.0;
    std::string start_ball = "Wood";
};

struct AcceptanceSuiteReport {
    std::string status = "passed"; // "passed" | "review" | "failed"
    std::string source;
    std::string original_client_alignment = "unverified";
    ShadowVerifyReport shadow_geometry;
    TopologyReport topology;
    std::optional<PlaytestProfileReport> playtest;
    std::optional<BranchCoverageReport> branch_coverage;
    std::optional<RevisitOcclusionReport> revisit_occlusion;
    std::vector<std::string> findings;
    std::filesystem::path report_path;

    std::string to_json(bool pretty = true) const;
    std::string to_text_summary() const;
};

/// Runs the integrated acceptance pipeline: static shadow geometry, 3D topology/softlocks,
/// playtest difficulty/repetition, full branch coverage, per-visit camera occlusion, and
/// frame-by-frame physics & shadow acceptance.
AcceptanceSuiteReport run_acceptance_suite(
    const std::filesystem::path& level_or_project,
    const AcceptanceSuiteOptions& opts);

} // namespace btk::verify
