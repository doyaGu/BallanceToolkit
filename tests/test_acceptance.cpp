#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>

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
