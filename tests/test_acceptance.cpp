#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>

#include "btk/verify/acceptance.hpp"
#include "btk/verify/playtest.hpp"

#include <cmath>

namespace {

btk::extract::SceneObject make_slab(
    std::string name, std::vector<std::string> groups,
    double x0, double x1, double z0, double z1, double y, bool visible = true) {
    btk::extract::SceneObject o;
    o.name = std::move(name);
    o.groups = std::move(groups);
    o.visible = visible;
    o.at = {0.5 * (x0 + x1), y, 0.5 * (z0 + z1)};
    o.packed.positions = {
        float(x0), float(y), float(z0), float(x1), float(y), float(z1), float(x1), float(y), float(z0),
        float(x0), float(y), float(z0), float(x0), float(y), float(z1), float(x1), float(y), float(z1),
    };
    o.packed.bbox_min = {x0, y, z0};
    o.packed.bbox_max = {x1, y, z1};
    return o;
}

} // namespace

TEST_CASE("analyze_playtest_profile distinguishes narrow/curved high-intensity runs from flat repetitive runs",
          "[acceptance][playtest]") {
    using namespace btk::verify;

    SECTION("Wide straight slow run flags flat stretch and straight repetition") {
        std::vector<btk::extract::SceneObject> scene = {
            make_slab("WideHall", {"Phys_Floors", "Shadow"}, 0, 260, -10, 10, 0),
        };
        std::vector<TraceRow> rows;
        // 1500 frames (~25 seconds) moving slowly straight along +X (0.15 u/frame = 9 u/s).
        for (int f = 1; f <= 1500; ++f) {
            TraceRow r;
            r.frame = f;
            r.pos = {5.0 + 0.15 * (f - 1), 2.0, 0.0};
            r.object_name = "Ball_Wood";
            r.keys = "W";
            r.keymask = 1;
            rows.push_back(r);
        }
        const auto rep = analyze_playtest_profile(scene, rows);
        INFO(rep.to_json());
        CHECK(rep.status == "review");
        CHECK(rep.grounded_frames == 1500);
        CHECK(rep.airborne_frames == 0);
        CHECK(rep.narrow_fraction == Catch::Approx(0.0));
        CHECK(rep.turns == 0);
        CHECK_FALSE(rep.flat_stretches.empty());
        CHECK(rep.repetition.motif_repetition_ratio > 0.7);
        CHECK(rep.repetition.same_layer_revisit_cells == 0);
    }

    SECTION("Narrow turning run with jump raises difficulty intensity and counts airborne jump") {
        std::vector<btk::extract::SceneObject> scene = {
            make_slab("BeamA", {"Phys_Floors", "Shadow"}, 0, 30, -0.9, 0.9, 0),
            make_slab("BeamB", {"Phys_Floors", "Shadow"}, 40, 80, -0.9, 0.9, 0),
        };
        std::vector<TraceRow> rows;
        int f = 1;
        // Fast approach on narrow 1.8u beam (edge clearance < 1.0u), slight zig-zag + airborne gap.
        for (int k = 0; k < 60; ++k, ++f) {
            TraceRow r;
            r.frame = f;
            r.pos = {2.0 + 0.45 * k, 2.0, 0.35 * std::sin(k * 0.25)};
            r.object_name = "Ball_Wood";
            r.keys = (k % 6 < 3) ? "WA" : "WD";
            r.keymask = (k % 6 < 3) ? 5 : 9;
            rows.push_back(r);
        }
        // Jump across 10u gap (x = 29 .. 41, 24 frames airborne).
        for (int k = 1; k <= 24; ++k, ++f) {
            const double t = double(k) / 24.0;
            TraceRow r;
            r.frame = f;
            r.pos = {29.0 + 12.0 * t, 2.0 + 4.0 * t * (1.0 - t), 0.0};
            r.object_name = "Ball_Wood";
            r.keys = "W";
            r.keymask = 1;
            rows.push_back(r);
        }
        // Land and roll on BeamB.
        for (int k = 1; k <= 60; ++k, ++f) {
            TraceRow r;
            r.frame = f;
            r.pos = {41.0 + 0.45 * k, 2.0, 0.35 * std::sin(k * 0.25)};
            r.object_name = "Ball_Wood";
            r.keys = (k % 6 < 3) ? "WA" : "WD";
            r.keymask = (k % 6 < 3) ? 5 : 9;
            rows.push_back(r);
        }
        const auto rep = analyze_playtest_profile(scene, rows);
        INFO(rep.to_json());
        CHECK(rep.jump_count == 1);
        CHECK(rep.airborne_frames >= 16);
        CHECK(rep.narrow_fraction > 0.8);
        CHECK(rep.peak_intensity > 0.45);
        CHECK(rep.mean_speed > 20.0);
    }
}

TEST_CASE("inspect_frame_physics detects static penetration and velocity teleports while passing clean runs",
          "[acceptance][physics]") {
    using namespace btk::verify;
    std::vector<btk::extract::SceneObject> scene = {
        make_slab("Deck", {"Phys_Floors", "Shadow"}, 0, 40, -5, 5, 0),
    };

    SECTION("Clean grounded roll passes with zero defects") {
        std::vector<TraceRow> rows;
        for (int f = 1; f <= 40; ++f) {
            rows.push_back({f, {2.0 + 0.4 * f, 2.0, 0.0}, 1, "Ball_Wood", "W", 1, true});
        }
        const auto rep = inspect_frame_physics(scene, rows);
        INFO(rep.to_json());
        CHECK(rep.status == "passed");
        CHECK(rep.penetration_frames == 0);
        CHECK(rep.teleport_frames == 0);
        CHECK(rep.max_penetration_depth < 0.05);
    }

    SECTION("Deep floor clipping and single-frame teleport are flagged") {
        std::vector<TraceRow> rows;
        for (int f = 1; f <= 20; ++f) {
            double y = (f >= 8 && f <= 10) ? 1.2 : 2.0; // 0.8u penetration into y=0 deck!
            double x = (f >= 15) ? (20.0 + 0.4 * f) : (2.0 + 0.4 * f); // huge teleport at f=15
            rows.push_back({f, {x, y, 0.0}, 1, "Ball_Wood", "W", 1, true});
        }
        const auto rep = inspect_frame_physics(scene, rows);
        INFO(rep.to_json());
        CHECK(rep.status == "failed");
        CHECK(rep.penetration_frames == 3);
        CHECK(rep.max_penetration_depth == Catch::Approx(0.8).margin(0.05));
        CHECK(rep.worst_penetration_object == "Deck");
        CHECK(rep.teleport_frames == 1);
    }
}

TEST_CASE("inspect_frame_shadows catches missing shadow receivers, intra-mesh overlap, and cross-mesh bleed",
          "[acceptance][shadow]") {
    using namespace btk::verify;

    SECTION("Matched visible shadow receiver passes 100%") {
        std::vector<btk::extract::SceneObject> scene = {
            make_slab("Floor", {"Phys_Floors"}, 0, 30, -4, 4, 0, false),
            make_slab("Floor_View1", {"Shadow"}, 0, 30, -4, 4, 0, true),
        };
        std::vector<TraceRow> rows;
        for (int f = 1; f <= 20; ++f) {
            rows.push_back({f, {2.0 + 0.5 * f, 2.0, 0.0}, 1, "Ball_Wood", "W", 1, true});
        }
        const auto rep = inspect_frame_shadows(scene, rows);
        INFO(rep.to_json());
        CHECK(rep.status == "passed");
        CHECK(rep.grounded_frames == 20);
        CHECK(rep.covered_frames == 20);
        CHECK(rep.missing_receiver_frames == 0);
        CHECK(rep.coverage_ratio == Catch::Approx(1.0));
        CHECK(rep.receivers_hit.at("Floor_View1") == 20);
    }

    SECTION("Missing Shadow group on floor fails with defect span") {
        std::vector<btk::extract::SceneObject> scene = {
            make_slab("Covered", {"Phys_Floors", "Shadow"}, 0, 15, -4, 4, 0, true),
            make_slab("Unshadowed", {"Phys_Floors"}, 15, 30, -4, 4, 0, true),
        };
        std::vector<TraceRow> rows;
        for (int f = 1; f <= 24; ++f) {
            rows.push_back({f, {3.0 + 1.0 * f, 2.0, 0.0}, 1, "Ball_Wood", "W", 1, true});
        }
        const auto rep = inspect_frame_shadows(scene, rows);
        INFO(rep.to_json());
        CHECK(rep.status == "failed");
        CHECK(rep.missing_receiver_frames > 0);
        REQUIRE_FALSE(rep.defect_spans.empty());
        CHECK(rep.defect_spans[0].kind == "missing_receiver");
        CHECK(rep.defect_spans[0].object == "Unshadowed");
    }

    SECTION("Stacked single-mesh Shadow overlap fails with intra_overlap") {
        auto stacked = make_slab("StackedShadow", {"Phys_Floors", "Shadow"}, 0, 30, -4, 4, 0, true);
        // Append a second upward slab at y=10 into the SAME Shadow mesh!
        auto upper = make_slab("Tmp", {"Shadow"}, 0, 30, -4, 4, 10, true);
        stacked.packed.positions.insert(
            stacked.packed.positions.end(), upper.packed.positions.begin(), upper.packed.positions.end());
        stacked.packed.bbox_max.y = 10.0;

        std::vector<TraceRow> rows;
        for (int f = 1; f <= 10; ++f) {
            rows.push_back({f, {4.0 + 1.0 * f, 2.0, 0.0}, 1, "Ball_Wood", "W", 1, true});
        }
        const auto rep = inspect_frame_shadows({stacked}, rows);
        INFO(rep.to_json());
        CHECK(rep.status == "failed");
        CHECK(rep.overlap_frames == 10);
    }
}

TEST_CASE("verify_branch_coverage requires all declared branches covered by clean physics+shadow traces",
          "[acceptance][branches]") {
    using namespace btk::verify;
    std::vector<btk::extract::SceneObject> scene = {
        make_slab("North", {"Phys_Floors", "Shadow"}, 0, 30, 4, 10, 0, true),
        make_slab("South", {"Phys_Floors", "Shadow"}, 0, 30, -10, -4, 0, true),
    };
    std::vector<TopologyBranchSpec> branches = {
        {"north", {{15, 0, 7}}, std::nullopt, 3.0},
        {"south", {{15, 0, -7}}, std::nullopt, 3.0},
    };
    BranchTraceInput t_north;
    t_north.id = "run_north";
    t_north.runtime = "libnmo";
    for (int f = 1; f <= 20; ++f) t_north.rows.push_back({f, {5.0 + f, 2.0, 7.0}, 1, "Ball_Wood", "W", 1, true});

    BranchTraceInput t_south;
    t_south.id = "run_south";
    t_south.runtime = "libnmo";
    for (int f = 1; f <= 20; ++f) t_south.rows.push_back({f, {5.0 + f, 2.0, -7.0}, 1, "Ball_Wood", "W", 1, true});

    const auto partial = verify_branch_coverage(scene, branches, {t_north});
    CHECK(partial.status == "failed");
    CHECK(partial.branches_covered == 1);
    CHECK(partial.uncovered_branches == std::vector<std::string>{"south"});

    const auto full = verify_branch_coverage(scene, branches, {t_north, t_south});
    INFO(full.to_json());
    CHECK(full.status == "passed");
    CHECK(full.branches_covered == 2);
    CHECK(full.all_covered);
    CHECK(full.physics_passed);
    CHECK(full.shadows_passed);
    CHECK(full.original_client_alignment == "unverified");
}
