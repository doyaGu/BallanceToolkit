#include <catch2/catch_test_macros.hpp>

#include "btk/autoplay/beam_policy.hpp"
#include "btk/autoplay/goal_policy.hpp"
#include "btk/autoplay/sector_policy.hpp"

#include <tuple>
#include <vector>

namespace {
using namespace btk::autoplay;

TEST_CASE("A clipped terrain probe defers extra seeds and biases a solo retry", "[autoplay][policy]") {
    const auto probe = goal_budget(10000, 3, kTerrainProbeTries, false);
    REQUIRE(probe.probe);
    REQUIRE(probe.initial_seeds == 1);
    REQUIRE(probe.first_seed == 0);
    const std::vector<GoalStage> expected{
        {GoalAction::seek, kRetryTries},
        {GoalAction::checkpoint, kRetryTries},
        {GoalAction::seek, kTerrainProbeTries},
    };
    CHECK(goal_stages(probe, {.at_checkpoint = true, .blocked_terrain = true}) == expected);
    CHECK(goal_budget(10000, 1, std::nullopt, true).first_seed == 2);
    CHECK(goal_budget(10000, 1, kTerrainProbeTries, true).first_seed == 0);
    CHECK(goal_budget(kLazySeedAt, 3, kLazySeedAt, false).initial_seeds == 3);
    CHECK(goal_budget(kLazySeedAt + 1, 3, std::nullopt, false).initial_seeds == 1);
}

TEST_CASE("Goal retries retain checkpoint, world and helix order", "[autoplay][policy]") {
    const auto budget = goal_budget(8000, 3, std::nullopt, false);
    const auto stages = goal_stages(budget, {
        .at_checkpoint = true, .blocked_terrain = true, .has_helix = true,
    });
    // World recovery runs first, even when a later helix cap is smaller.
    // The helix at exactly the total limit must only follow the final seek.
    const std::vector<GoalStage> expected{
        {GoalAction::seek, 1200}, {GoalAction::helix}, {GoalAction::checkpoint, 1200},
        {GoalAction::seek, 2400}, {GoalAction::expand_seeds},
        {GoalAction::seek, 3600}, {GoalAction::retry_world},
        {GoalAction::seek, 7200}, {GoalAction::retry_world},
        {GoalAction::seek, 4000}, {GoalAction::helix},
        {GoalAction::seek, 8000}, {GoalAction::helix},
    };
    CHECK(stages == expected);
}

TEST_CASE("Goal search skips exhausted retries and respects strict caps", "[autoplay][policy]") {
    const auto budget = goal_budget(kWorldRetryAt, 1, std::nullopt, false);
    const std::vector<GoalStage> expected{
        {GoalAction::seek, kRetryTries}, {GoalAction::seek, kWorldRetryAt},
    };
    CHECK(goal_stages(budget, {.at_checkpoint = true, .mechanisms_tried = true,
                              .blocked_terrain = true}) == expected);

    const auto solo = goal_budget(kWorldRetryAt + 1, 1, std::nullopt, false);
    const std::vector<GoalStage> retry{
        {GoalAction::seek, kWorldRetryAt}, {GoalAction::seek, kWorldRetryAt},
        {GoalAction::retry_world}, {GoalAction::seek, kWorldRetryAt + 1},
    };
    CHECK(goal_stages(solo, {.blocked_terrain = true}) == retry);
}

TEST_CASE("Sector exits favor fewer breaks, earlier frames and forward speed", "[autoplay][policy]") {
    const std::vector<SectorExit> exits{
        {100, "Stone", 5, {1, 0.0}}, {120, "Wood", 1}, {120, "Wood", 2}, {121, "Wood", 6},
    };
    auto solo = rank_sector_exits(exits, 1);
    CHECK(solo.keep == std::vector<std::size_t>{2});
    CHECK(solo.discard == std::vector<std::size_t>{1, 3, 0});
    auto none = rank_sector_exits(exits, 0);
    CHECK(none.keep.empty());
    CHECK(none.discard == std::vector<std::size_t>{0, 1, 2, 3});
    CHECK(rank_sector_exits({}, 1).keep.empty());
}

TEST_CASE("Sector exits extend the frame margin only for a different viable ball", "[autoplay][policy]") {
    const std::vector<SectorExit> exits{
        {100, "Wood", 1}, {146, "Wood", 4}, {190, "Stone", 2},
        {191, "Paper", 3}, {146, "Paper", 2, {1, 1.0}},
    };
    const auto selected = rank_sector_exits(exits, 5);
    CHECK(selected.keep == std::vector<std::size_t>{0, 2});
    CHECK(selected.discard == std::vector<std::size_t>{1, 3, 4});
}

TEST_CASE("Sector exits retain useful speed gains after prioritizing ball diversity", "[autoplay][policy]") {
    const std::vector<SectorExit> exits{
        {100, "Wood", 1}, {101, "Wood", 1.06}, {102, "Wood", 1.4},
        {110, "Stone", 0.9, {0, 9.0}}, {111, "Paper", 0.5, {0, 1.0}},
    };
    const auto selected = rank_sector_exits(exits, 5);
    CHECK(selected.keep == std::vector<std::size_t>{0, 4, 3, 2});
    CHECK(selected.discard == std::vector<std::size_t>{1});
}

BeamChoice choice(int parent, int key, double score, double x = 0) {
    BeamChoice c;
    c.branch_idx = parent;
    c.key_mask = key;
    c.score.primary = score;
    c.probe.at.x = x;
    c.probe.keys = key;
    return c;
}

TEST_CASE("Beam selection prioritizes reaching the target and keeps stable ties", "[autoplay][policy]") {
    std::vector<BeamChoice> options{choice(0, 1, 99), choice(0, 2, 1), choice(0, 3, 1)};
    options[1].score.reached = options[2].score.reached = true;
    auto picks = pick_beam_candidates(options, 1);
    REQUIRE(picks.size() == 1);
    CHECK(std::get<1>(picks[0]) == 2);
    CHECK(pick_beam_candidates(options, 0).empty());
    CHECK(pick_beam_candidates({}, 2).empty());
}

TEST_CASE("Beam selection prefers distinct parents before filling unused slots", "[autoplay][policy]") {
    const std::vector<BeamChoice> options{
        choice(0, 1, 10), choice(0, 2, 9.9, 5), choice(1, 3, 9.8, 0.1),
        choice(1, 4, 9, 3), choice(1, 4, 8, 7),
    };
    const auto picks = pick_beam_candidates(options, 6);
    REQUIRE(picks.size() == 4);
    CHECK(std::get<1>(picks[0]) == 1);
    CHECK(std::get<1>(picks[1]) == 4);
    CHECK(std::get<2>(picks[1]).at.x == 3);
    CHECK(std::get<1>(picks[2]) == 2);
    CHECK(std::get<1>(picks[3]) == 3);
}

TEST_CASE("A two-slot beam follows diversity, similarity and fallback order", "[autoplay][policy]") {
    std::vector<BeamChoice> options{
        choice(0, 1, 10), choice(0, 1, 9.9, 10), choice(0, 2, 9.8, 3),
        choice(1, 3, 9.9, 0.1), choice(1, 4, 6, 4),
    };
    auto second_key = [&] {
        auto picks = pick_beam_candidates(options, 2);
        REQUIRE(picks.size() == 2);
        return std::get<1>(picks[1]);
    };
    CHECK(second_key() == 4);
    options.back().score.primary = 5.9;
    CHECK(second_key() == 2);
    options.pop_back();
    options[2].probe.at.x = 0;
    CHECK(second_key() == 3);
    options.resize(2);
    CHECK(pick_beam_candidates(options, 2).size() == 1);
}

TEST_CASE("Tied alignment retains the prior score order at all beam widths", "[autoplay][policy]") {
    std::vector<BeamChoice> options{choice(0, 1, 20), choice(0, 2, 0), choice(0, 3, 0.9)};
    options[2].offset = 2;
    for (int width : {2, 3}) {
        auto picks = pick_beam_candidates(options, width);
        REQUIRE(picks.size() >= 2);
        CHECK(std::get<1>(picks[1]) == 3);
    }
}

TEST_CASE("Single-parent beam weighs lateral offset after the best score", "[autoplay][policy]") {
    std::vector<BeamChoice> options{choice(0, 1, 10), choice(0, 2, 9), choice(0, 3, 8)};
    options[1].offset = 3;
    const auto picks = pick_beam_candidates(options, 2);
    REQUIRE(picks.size() == 2);
    CHECK(std::get<1>(picks[1]) == 3);
}

} // namespace
