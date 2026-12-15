"""Regression checks for reusable route operations."""

import math
import os
import sys
import unittest
from contextlib import closing
from dataclasses import replace
from pathlib import Path
from tempfile import TemporaryDirectory
from types import SimpleNamespace

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

try:
    import numpy as np
except ModuleNotFoundError as error:
    if error.name != "numpy":
        raise
    raise unittest.SkipTest("Ballance autoplay tests require NumPy") from error

from ballance.autoplay.book import Book
from ballance.autoplay.guide import (
    NOWHERE, SETTLE_TRIES, Flight, Guide, Lift, Ways, _flight_allowed, part_kind,
)
from ballance.autoplay.modules import BridgeSwitch, FanField, Pusher
from ballance.autoplay.seek import (
    DropBridge, LowerStack, PressSwitch, RaiseLift, ReachFloor, Seeker, SlidePusher, Try,
)
from ballance.autoplay.sim import Sim
from ballance.runtime.control import State, read_state as _state
from ballance.runtime.run_input import retail_start_ball
from ballance.autoplay.solve import Solver
from ballance.autoplay.space import _holding
from ballance.autoplay.steer import format_points, parse
from ballance.autoplay.terrain import Terrain
from ballance.core.nmo import Nmo

ROOT = Path(__file__).resolve().parents[1]


class RouteInputTests(unittest.TestCase):
    def test_precision_points_survive_route_editing(self):
        route = parse('0,0;10,2,,precision;20,0,,rush;30,0,,60')
        self.assertTrue(route[1].precision)
        self.assertEqual(format_points(route), '0,0;10,2,,precision;20,0,,rush;30,0,,60')


def ground(*floors):
    """Level floors, each (x0, x1, z0, z1, height), as a Terrain."""
    layers = {}
    for x0, x1, z0, z1, h in floors:
        for i in range(x0, x1):
            for j in range(z0, z1):
                layers.setdefault((i, j), []).append(float(h))
    return Terrain(layers, set(), {}, set(), {})


class GuideTests(unittest.TestCase):
    def test_leaps_a_gap_and_goes_round_once_the_leap_is_blamed(self):
        # two floors with a gap of five between them, and a long way round it
        terrain = ground(
            (0, 10, 0, 4, 0), (15, 26, 0, 4, 0), (0, 4, 4, 30, 0), (0, 26, 30, 34, 0),
            (22, 26, 4, 30, 0),
        )
        guide = Guide(terrain, (24.5, 0.0, 1.5))
        start = (2.5, 2.0, 1.5)
        guide.start_from(start, 'Wood')
        straight = guide.remaining(start, 'Wood')
        self.assertLess(straight, 60)
        self.assertTrue(all(p[2] < 4 for p in guide.ahead(start, 'Wood', 100)))
        for tries in range(1, 40):
            guide.tries = tries * SETTLE_TRIES
            guide.learn(start, 'Wood', 100.0, (10.0, -30.0, 1.5), 30.0)
        self.assertGreater(guide.remaining(start, 'Wood'), straight)
        self.assertTrue(any(p[2] > 28 for p in guide.ahead(start, 'Wood', 200)))

    def test_a_kind_of_step_that_fails_costs_more_everywhere(self):
        # two gaps alike, far apart: failing at one makes the other dearer too
        terrain = ground((0, 10, 0, 4, 0), (15, 40, 0, 4, 0), (45, 56, 0, 4, 0))
        book = Book()
        first = Guide(terrain, (54.5, 0.0, 1.5), book=book)
        before = first.remaining((30.5, 2.0, 1.5), 'Wood')
        at = (2.5, 2.0, 1.5)
        first.start_from(at, 'Wood')
        for _ in range(10):
            first.learn(at, 'Wood', 30.0, (10.0, -30.0, 1.5), 8.0)
        later = Guide(terrain, (54.5, 0.0, 1.5), book=book)
        self.assertGreater(later.remaining((30.5, 2.0, 1.5), 'Wood'), before + 20)
        self.assertEqual(later.remaining((30.5, 2.0, 1.5), 'Stone'), before)

    def test_a_leap_faster_than_a_ball_goes_is_doubted_unless_a_run_down_gives_it(self):
        # a gap of eight on the level: more than a ball's own speed carries it over
        level = Guide(ground((0, 10, 0, 4, 0), (18, 28, 0, 4, 0)), (26.5, 0.0, 1.5))
        # the same gap at the foot of a slope down to it
        slope = ground((0, 10, 0, 4, 0), (18, 28, 0, 4, 0))
        for i in range(0, 10):
            for j in range(0, 4):
                slope.layers[(i, j)] = [float(10 - i)]
        guide = Guide(slope, (26.5, 0.0, 1.5))
        self.assertLess(guide.remaining((1.5, 11.0, 1.5), 'Wood'), 80)
        self.assertGreater(level.remaining((1.5, 2.0, 1.5), 'Wood'), 200)

    def test_a_retry_can_relax_flight_doubt_without_forgetting_failures(self):
        terrain = ground((0, 10, 0, 4, 0), (18, 28, 0, 4, 0))
        ways = Ways(terrain)
        goal, start = (26.5, 0.0, 1.5), (1.5, 2.0, 1.5)
        normal = Guide(ways, goal)
        book = Book()
        relaxed = Guide(ways, goal, book=book, flight_doubt=0.0)
        before = relaxed.remaining(start, 'Wood')
        self.assertLess(before, normal.remaining(start, 'Wood'))
        for kind in ways.kinds:
            if kind[0] == 'flight':
                book.step('Wood', kind, won=False)
        again = Guide(ways, goal, book=book, flight_doubt=0.0)
        self.assertGreater(again.remaining(start, 'Wood'), before)

    def test_no_way_known_is_further_than_any_way(self):
        guide = Guide(ground((0, 4, 0, 4, 0), (60, 64, 0, 4, 0)), (62.5, 0.0, 1.5))
        self.assertGreater(guide.remaining((1.5, 2.0, 1.5), 'Wood'), NOWHERE)
        self.assertEqual(guide.ahead((1.5, 2.0, 1.5), 'Wood', 10), [])

    def test_a_trafo_on_the_way_changes_the_ball(self):
        terrain = ground((0, 30, 0, 3, 0))
        guide = Guide(terrain, (28.5, 0.0, 1.5), trafos={'P_Trafo_Stone_01': (15.5, 0.0, 1.5)})
        # the trafo fills the strip: no way past it as wood, so none ends as wood
        self.assertLess(guide.remaining((1.5, 2.0, 1.5), 'Wood'), 60)
        self.assertGreater(guide.remaining((20.5, 2.0, 1.5), 'Wood'), 0)
        self.assertIn(((27, 1, 0), 'Stone'), guide.cost)

    def test_trafo_range_is_measured_from_the_ball_centre(self):
        terrain = ground((0, 14, 0, 6, 0), (0, 14, 0, 6, 5))
        ways = Ways(terrain, trafos={'P_Trafo_Stone_01': (5.5, 0.0, 2.5)})

        self.assertEqual(ways.switch.get((8, 2, 0)), 'Stone')
        self.assertNotIn((9, 2, 0), ways.switch)
        self.assertNotIn((5, 2, 1), ways.switch)
        self.assertNotIn((8, 2, 0), ways.regular().switch)

    def test_a_steep_slope_favours_changing_to_a_lighter_ball(self):
        terrain = ground((0, 32, 0, 7, 0), (0, 10, 7, 18, 0))
        for (i, j), heights in terrain.layers.items():
            heights[0] = max(0, i - 10) * 0.73
        guide = Guide(terrain, (30.5, 14.6, 3.5),
                      trafos={'P_Trafo_Paper_01': (5.5, 0.0, 13.5)})
        start = (2.5, 2.0, 3.5)

        for ball in ('Stone', 'Wood'):
            steps = guide.steps(start, ball, 100.0)
            self.assertTrue(any(guide.place(step)[2] >= 10 for _, step, _, _ in steps))
            self.assertEqual(steps[-1][2], 'Paper')
        self.assertTrue(all(ball == 'Paper' for _, _, ball, _ in guide.steps(start, 'Paper', 100)))
        self.assertTrue(all(p[2] < 7 for p in guide.ahead(start, 'Paper', 100)))
        regular = Guide(guide.ways.regular(), guide.goal)
        self.assertTrue(all(p[2] < 7 for p in regular.ahead(start, 'Wood', 100)))

    def test_light_balls_go_around_an_obstructed_launch(self):
        terrain = ground(
            (0, 10, 0, 4, 0), (18, 30, 0, 4, 0), (0, 4, 4, 60, 0),
            (0, 30, 60, 64, 0), (26, 30, 4, 60, 0),
        )
        name = 'MovablePlank'
        blocked = {(i, j, 0): name for i in (8, 9) for j in range(4)}
        terrain.layers[(9, 1)].append(8.0)
        ways = Ways(terrain, in_way=blocked, on_top={(9, 1, 1): name})
        guide = Guide(ways, (28.5, 0.0, 1.5), flight_doubt=0.0)
        start = (2.5, 2.0, 1.5)

        self.assertTrue(any(p[2] > 55 for p in guide.ahead(start, 'Paper', 120.0)))
        kinds = {guide.ways.kinds[kind] for _, _, _, kind in guide.steps(start, 'Stone', 120.0)}
        self.assertIn(('blocked launch', 'MovablePlank'), kinds)

    def test_momentum_route_crosses_a_valley_with_continuous_support(self):
        heights = (4, 4, 3.2, 2.4, 1.6, 0.8, 0, 0.8, 1.6, 2.4, 3.2, 4, 4)
        terrain = ground(*((i, i + 1, 0, 5, h) for i, h in enumerate(heights)))
        ways = Ways(terrain).with_momentum()
        self.assertIsNotNone(ways)
        guide = Guide(ways, (12.5, 4.0, 2.5))
        steps = guide.steps((0.5, 6.0, 2.5), 'Stone', 30.0)
        self.assertIn(('momentum',), {ways.kinds[kind] for _, _, _, kind in steps})

        for j in range(5):
            del terrain.layers[(6, j)]
        self.assertIsNone(Ways(terrain).with_momentum())

    def test_wide_run_uses_the_interior_of_the_slope(self):
        heights = (4, 4, 3.2, 2.4, 1.6, 0.8, 0, 0.8, 1.6, 2.4, 3.2, 4, 4)
        terrain = ground(*((i, i + 1, 0, 7, h) for i, h in enumerate(heights)))

        def run_lanes():
            ways = Ways(terrain).with_momentum(clearance=2)
            self.assertIsNotNone(ways)
            run = ways.kinds.index(('momentum',))
            return {
                node[1] for node, edges in ways.back.items()
                if any(k == run and prior[1] == node[1] for prior, _, k in edges)
            }

        self.assertEqual(run_lanes(), {2, 3, 4})

        for i in range(3, 10):
            terrain.layers[(i, 0)] = [10.0]
        self.assertEqual(run_lanes(), {3, 4})

    def test_side_slope_does_not_penalise_perpendicular_travel(self):
        # Gentle road rising along +Z next to a steep side bank rising along +X.
        terrain = ground((0, 12, 0, 20, 0))
        for (i, j), heights in terrain.layers.items():
            heights[0] = j * 0.15 + max(0, i - 3) * 0.73
        guide = Guide(terrain, (1.5, 19 * 0.15, 19.5))
        steps = guide.steps((1.5, 2.0, 1.5), 'Wood', 40.0)
        kinds = [guide.ways.kinds[k] for _, _, _, k in steps]
        self.assertFalse(any(k[0] == 'grade' and k[1] > 0.55 for k in kinds))
        self.assertLess(guide.remaining((1.5, 2.0, 1.5), 'Wood'), 40.0)

    def test_borderline_flight_has_mild_doubt_while_unrealistic_jump_stays_dear(self):
        # 10-cell centre-to-centre jump with 1.2 drop needs ~0.64 speed (just over Wood's 0.60).
        borderline = ground((0, 10, 0, 4, 1.2), (19, 30, 0, 4, 0.0))
        ways = Ways(borderline)
        start, goal = (2.5, 3.2, 1.5), (28.5, 0.0, 1.5)
        doubted = Guide(ways, goal).remaining(start, 'Wood')
        relaxed = Guide(ways, goal, flight_doubt=0.0).remaining(start, 'Wood')
        self.assertGreater(doubted - relaxed, 0.0)
        self.assertLess(doubted - relaxed, 30.0)

        # Level 8-cell gap (~0.854 speed) still carries heavy doubt.
        steep = Ways(ground((0, 10, 0, 4, 0.0), (18, 28, 0, 4, 0.0)))
        self.assertGreater(
            Guide(steep, (26.5, 0.0, 1.5)).remaining((1.5, 2.0, 1.5), 'Wood')
            - Guide(steep, (26.5, 0.0, 1.5), flight_doubt=0.0).remaining((1.5, 2.0, 1.5), 'Wood'),
            200.0,
        )

    def test_upward_kicker_lip_lowers_required_flight_speed_while_cliff_does_not(self):
        # 12-cell level gap: unreachable on a flat rim, feasible off a continuous upward lip.
        flat = ground((0, 10, 0, 4, 0.0), (22, 30, 0, 4, 0.0))
        kicker = ground((0, 10, 0, 4, 0.0), (22, 30, 0, 4, 0.0))
        for i in range(4, 10):
            for j in range(4):
                kicker.layers[(i, j)] = [(i - 9) * 0.4]
        for i in range(0, 4):
            for j in range(4):
                kicker.layers[(i, j)] = [-2.0]
        cliff = ground((0, 10, 0, 4, 0.0), (22, 30, 0, 4, 0.0))
        for i in range(0, 9):
            for j in range(4):
                cliff.layers[(i, j)] = [-5.0]

        goal = (26.5, 0.0, 1.5)
        kicker_guide = Guide(kicker, goal, flight_doubt=0.0)
        flat_guide = Guide(flat, goal, flight_doubt=0.0)
        cliff_guide = Guide(cliff, goal, flight_doubt=0.0)
        self.assertLess(kicker_guide.remaining((5.5, 0.4, 1.5), 'Wood'), 80.0)
        self.assertGreater(flat_guide.remaining((5.5, 2.0, 1.5), 'Wood'), NOWHERE)
        self.assertGreater(cliff_guide.remaining((9.5, 2.0, 1.5), 'Wood'), NOWHERE)

    def test_failed_jump_drifted_into_abyss_is_blamed_not_credited(self):
        terrain = ground((0, 10, 0, 4, 0.0), (15, 26, 0, 4, 0.0))
        book = Book()
        guide = Guide(terrain, (24.5, 0.0, 1.5), book=book)
        start = (2.5, 2.0, 1.5)
        guide.start_from(start, 'Wood')
        # Ball fell in the gap and drifted past the far rim before hitting the death plane.
        guide.learn(start, 'Wood', 40.0, (16.0, -30.0, 1.5), 10.0)
        flights = [(k, v) for k, v in book.steps.items() if '|flight|' in k]
        self.assertTrue(flights)
        self.assertTrue(all(wins == 0 and losses >= 1 for _, (wins, losses) in flights))

    def test_grounded_failure_blames_matching_vertical_layer(self):
        # Upper and lower decks overlap in XZ; path runs on the upper deck then drops down.
        terrain = ground((0, 14, 0, 4, 12.0), (12, 24, 0, 4, 0.0))
        guide = Guide(terrain, (22.5, 0.0, 1.5))
        start = (1.5, 14.0, 1.5)
        guide.start_from(start, 'Wood')
        before = dict(guide.extra)
        # Failure recorded while still grounded on the upper deck at x=12.5, y=14.0.
        guide.learn(start, 'Wood', 40.0, (12.5, 14.0, 1.5), 12.0)
        blamed_heights = [guide.place(u)[1] for (u, _, _) in guide.extra if (u, _, _) not in before]
        self.assertTrue(any(abs(h - 12.0) < 0.5 for h in blamed_heights))


class SearchTests(unittest.TestCase):
    def test_switch_goal_waits_for_the_bridge_in_its_road_pose(self):
        switch = BridgeSwitch('bridge', (20.0, 3.0, 10.0), (0.0, 1.0))
        goal = PressSwitch(switch, 17)
        stone = SimpleNamespace(
            ball='Stone', at=(20.0, 5.0, 6.0), turns={17: (0.0, -1.0, 0.0)},
            bodies={17: ('Bridge', (20.0, 3.0, 10.0))},
        )
        wood = SimpleNamespace(ball='Wood', at=stone.at)
        self.assertTrue(goal.actions(stone))
        self.assertFalse(goal.actions(wood))
        self.assertFalse(goal.reached(stone))
        stone.turns[17] = (0.0, 0.0, 1.0)
        self.assertFalse(goal.reached(stone))
        stone.turns[17] = (0.0, 0.0, -1.0)
        self.assertTrue(goal.reached(stone))
        stone.bodies[17] = ('Bridge', (120.0, 3.0, 10.0))
        self.assertFalse(goal.reached(stone))

    def test_guide_can_require_a_material_at_a_subgoal(self):
        terrain = ground((0, 20, 0, 4, 0))
        guide = Guide(terrain, (18.5, 0.0, 1.5), goal_ball='Stone')
        at = (2.5, 2.0, 1.5)
        self.assertLess(guide.remaining(at, 'Stone'), 30.0)
        self.assertGreater(guide.remaining(at, 'Wood'), NOWHERE)
        through_trafo = Guide(
            terrain, guide.goal, goal_ball='Stone', trafos={'P_Trafo_Stone_01': (9.5, 0, 1.5)},
        )
        self.assertLess(through_trafo.remaining(at, 'Wood'), 50.0)

    def test_lift_steers_into_the_air_and_waits_for_landing_height(self):
        terrain = ground((0, 8, 0, 5, 7), (12, 18, 1, 4, 15))
        fan = FanField((7.5, 1.0, 1.5), (9.5, 17.0, 3.5))
        guide = Guide(terrain, (16.5, 15.0, 2.5), [fan])
        state = SimpleNamespace(at=(1.5, 9.0, 2.5), ball='Paper')
        seeker = SimpleNamespace(guide=guide)
        guide.start_from(state.at, state.ball)
        lift = next(
            guide.condition(step) for step in guide.steps(state.at, state.ball, 30)
            if isinstance(guide.condition(step), Lift)
        )
        self.assertFalse(any(
            isinstance(guide.condition(step), Lift)
            for step in guide.steps(state.at, 'Wood', 30)
        ))

        command, _ = Seeker.guided(seeker, state, 30, rush=True)
        takeoff, landing = parse(command.split()[-1])[-2:]
        self.assertEqual((takeoff.x, takeoff.z), (8.5, 2.5))
        self.assertGreater(takeoff.y, lift.height)
        self.assertLessEqual(takeoff.y, lift.ceiling)
        self.assertGreaterEqual(landing.x, 12.0)
        self.assertIsNone(landing.y)

    def test_flight_requires_reachable_speed_and_keeps_the_launch_point(self):
        terrain = ground(
            (0, 10, 0, 4, 0), (18, 28, 0, 4, 0), (0, 4, 4, 36, 0),
            (0, 28, 36, 40, 0), (24, 28, 4, 36, 0),
        )
        guide = Guide(terrain, (26.5, 0.0, 1.5), flight_doubt=0.0)
        state = SimpleNamespace(at=(2.5, 2.0, 1.5), ball='Wood', velocity=(0.0, 0.0, 0.0))
        seeker = Seeker.__new__(Seeker)
        seeker.guide = guide
        guide.start_from(state.at, state.ball)
        jump = next(
            step for step in guide.steps(state.at, state.ball, 32)
            if isinstance(guide.condition(step), Flight)
        )
        self.assertTrue(any(p[2] >= 36 for p in guide.ahead(state.at, 'Paper', 140)))

        command, _ = seeker.guided(state, 32)
        points = parse(command.split()[-1])
        for point, node in zip(points, jump[:2]):
            x, _, z = guide.place(node)
            self.assertEqual((point.x, point.z), (x, z))
        self.assertEqual(points[0].hold, -1)

    def test_side_push_uses_supported_ground_off_the_pivot(self):
        state = SimpleNamespace(
            at=(25.0, 2.0, 12.0),
            bodies={1: ('Arm', (0.0, 2.0, 0.0))},
            turns={1: tuple(np.eye(3).ravel())},
        )
        seeker = SimpleNamespace(
            parts={1: SimpleNamespace(name='Arm')},
            restless=set(),
            _corners=lambda _: np.array([[-0.5, -1, -12], [0.5, 1, 12]]),
            supported=lambda p: abs(p[0]) <= 6 and p[2] > 0,
        )

        pushes = Seeker.side_pushes(seeker, state)

        self.assertEqual(len(pushes), 4)
        for _, (approach, push, settle) in pushes:
            start = parse(approach.split()[-1])[0]
            end = parse(push.split()[-1])[0]
            self.assertEqual(start.z, end.z)
            self.assertGreater(start.z, 0)
            self.assertEqual(start.x, -end.x)
            self.assertEqual(end.hold, -1)
            self.assertTrue(settle.endswith(' 0'))

    def test_idle_sampling_detects_delayed_plate_motion(self):
        class IdleGame:
            frame = 0

            def step(self, frames, keys):
                self.frame += frames
                height = -2.0 if self.frame >= 480 else 0.0
                return SimpleNamespace(bodies={1: ('Plate', (0.0, height, 0.0))})

            def close(self):
                pass

        seeker = SimpleNamespace(
            root_sim=SimpleNamespace(fork=IdleGame, state=SimpleNamespace(bodies={})),
            began={1: ('Plate', (0.0, 0.0, 0.0))},
        )
        self.assertEqual(Seeker._restless(seeker), {1})

    def test_idle_sampling_keeps_a_part_moved_before_retry(self):
        state = SimpleNamespace(bodies={1: ('Pusher', (5.0, 0.0, 0.0))})
        game = SimpleNamespace(step=lambda *_: state, close=lambda: None)
        seeker = SimpleNamespace(
            root_sim=SimpleNamespace(state=state, fork=lambda: game),
            began={1: ('Pusher', (0.0, 0.0, 0.0))},
        )
        self.assertEqual(Seeker._restless(seeker), set())

    def test_fallen_part_is_removed_even_if_it_is_still_moving(self):
        name = 'Crate'
        guide = Guide(ground((0, 8, 0, 4, 0)), (6.5, 0.0, 1.5))
        seeker = Seeker.__new__(Seeker)
        seeker.base = guide
        seeker.parts = {1: SimpleNamespace(name=name)}
        seeker.began = {1: (name, (4.5, 2.0, 1.5))}
        seeker.restless = {1}
        seeker.late = set()
        fallen = SimpleNamespace(bodies={1: (name, (4.5, -32.0, 1.5))})
        moved = seeker.moved(fallen)
        self.assertEqual(seeker.lies(moved), {(1, None)})

    def test_pusher_opens_along_its_axis_and_exits_across_the_lane(self):
        slide = SlidePusher(Pusher('gate', (0.0, -1.0)), 2, (25.5, 2.0, 12.5))
        state = SimpleNamespace(ball='Stone', at=(25.5, 2.0, 25.5),
                                bodies={2: ('gate', (21.5, 2.0, 12.5))})
        self.assertFalse(slide.reached(state))
        state.bodies[2] = ('gate', (25.5, 2.0, 9.5))
        self.assertTrue(slide.reached(state))
        state.bodies[2] = ('gate', (25.5, 2.0, 49.5))
        self.assertFalse(slide.reached(state))
        _, (command,) = slide.actions(state)[0]
        start, end = parse(command.split()[-1])
        self.assertEqual(start.x, end.x)
        self.assertGreater(start.z, end.z)
        target = Solver._pusher_exit(slide, (50.0, 3.0, 12.0), 'Stone')
        self.assertGreater(target.approach[0], slide.start[0])
        self.assertEqual(target.approach[2], slide.start[2])

    def test_stack_requires_the_stone_to_land_and_the_ball_to_retreat(self):
        stack = LowerStack('stack', (16.0, 2.5, 20.0), 3, (16.0, 7.3, 20.0), (-1.0, 0.0))
        state = SimpleNamespace(ball='Wood', at=(25.0, 2.0, 20.0), bodies={3: ('Stone', stack.start)})
        self.assertFalse(stack.reached(state))
        self.assertEqual(stack.actions(state), [])

        state.ball = 'Stone'
        _, action = stack.actions(state)[0]
        align, push, retreat = [parse(command.split()[-1])[0] for command in action[:3]]
        self.assertGreater(align.x, stack.crate[0])
        self.assertLess(push.x, stack.crate[0])
        self.assertGreater(retreat.x, align.x)

        state.bodies[3] = ('Stone', (21.0, 2.5, 20.0))
        self.assertFalse(stack.deployed(state))
        state.bodies[3] = ('Stone', (16.0, 2.5, 20.0))
        self.assertTrue(stack.reached(state))
        state.at = (10.0, 2.0, 20.0)
        self.assertTrue(stack.deployed(state))
        self.assertFalse(stack.reached(state))
        self.assertTrue(replace(stack, through=True).reached(state))

    def test_stack_runout_needs_a_route_beyond_the_landing(self):
        stack = LowerStack('stack', (3.5, 2.5, 2.5), 3, (3.5, 7.3, 2.5), (1.0, 0.0))
        pocket = ground((6, 15, 0, 5, 0))
        bend = ground((6, 15, 0, 5, 0), (10, 14, 5, 24, 0))
        self.assertFalse(Solver._stack_runout(stack, Ways(pocket)))
        self.assertTrue(Solver._stack_runout(stack, Ways(bend)))

    def test_state_parses_grounded_and_death_blames_grounded_point(self):
        line = (
            '{"frame":120,"gameplay":{"deaths":1,"checkpoints":0,"finished":false,'
            '"grounded":[9.5,2.0,1.5]},"ball":{"name":"Ball_Wood",'
            '"position":[18.0,-32.0,1.5],"velocity":[0.3,-0.8,0.0]}}'
        )
        parsed = _state(line)
        self.assertEqual(parsed.grounded, (9.5, 2.0, 1.5))

        seen = []
        guide = SimpleNamespace(
            learn=lambda at, ball, cells, ended, failed: seen.append((ended, failed)),
            book=SimpleNamespace(option=lambda *_: None),
        )
        parent = SimpleNamespace(
            state=State(100, 0, 0, False, 'Wood', (2.5, 2.0, 1.5), (0.0, 0.0, 0.0), {}, None),
            guide=guide, came={},
        )
        closed = []
        sim = SimpleNamespace(state=parsed, close=lambda: closed.append(True))
        seeker = Seeker.__new__(Seeker)
        seeker.frames, seeker.racing = 0, False
        seeker.root = SimpleNamespace(state=parent.state)
        attempt = Try(parent, 'go 16', ['steer 100 0 18,1.5'], sim, way=16.0)
        self.assertIsNone(seeker._end(attempt))
        self.assertEqual(closed, [True])
        self.assertEqual(seen, [((9.5, 2.0, 1.5), 8.0)])

    def test_dynamic_zone_keeps_fast_aligned_state_beside_slow_early_arrival(self):
        terrain = ground((0, 12, 0, 4, 0.0), (17, 28, 0, 4, 0.0))
        guide = Guide(terrain, (26.5, 0.0, 1.5), flight_doubt=0.0)
        guide.start_from((1.5, 2.0, 1.5), 'Wood')

        class StubSim:
            def __init__(self, state):
                self.state = state
                self.closed = False

            def fork(self):
                return StubSim(self.state)

            def step(self, frames, keys):
                return self.state

            def close(self):
                self.closed = True

        root_state = State(0, 0, 0, False, 'Wood', (1.5, 2.0, 1.5), (0.0, 0.0, 0.0), {}, None)
        seeker = Seeker(guide, StubSim(root_state), log=lambda *_: None)

        slow_state = State(100, 0, 0, False, 'Wood', (8.5, 2.0, 1.5), (0.05, 0.0, 0.0), {}, None)
        fast_state = State(130, 0, 0, False, 'Wood', (8.5, 2.0, 1.5), (0.42, 0.0, 0.0), {}, None)
        faster_state = State(160, 0, 0, False, 'Wood', (8.5, 2.0, 1.5), (0.55, 0.0, 0.0), {}, None)

        n_slow = seeker._end(Try(seeker.root, 'go 8', [], StubSim(slow_state)))
        n_fast = seeker._end(Try(seeker.root, 'rush 8', [], StubSim(fast_state)))
        self.assertIsNotNone(n_slow)
        self.assertIsNotNone(n_fast)
        self.assertNotEqual(n_slow.key, n_fast.key)
        self.assertIn(n_slow.key, seeker.nodes)
        self.assertIn(n_fast.key, seeker.nodes)

        n_faster = seeker._end(Try(seeker.root, 'runup 8', [], StubSim(faster_state)))
        self.assertIsNotNone(n_faster)
        self.assertEqual(n_faster.key, n_fast.key)
        self.assertIs(seeker.nodes[n_fast.key], n_faster)

        # Open road with no jump/slope/mechanism ahead keeps a single base key.
        open_guide = Guide(ground((0, 40, 0, 8, 0.0)), (38.5, 0.0, 3.5))
        open_guide.start_from((1.5, 2.0, 3.5), 'Wood')
        open_root = State(0, 0, 0, False, 'Wood', (1.5, 2.0, 3.5), (0.0, 0.0, 0.0), {}, None)
        open_seeker = Seeker(open_guide, StubSim(open_root), log=lambda *_: None)
        open_slow = State(50, 0, 0, False, 'Wood', (8.5, 2.0, 3.5), (0.05, 0.0, 0.0), {}, None)
        open_fast = State(70, 0, 0, False, 'Wood', (8.5, 2.0, 3.5), (0.45, 0.0, 0.0), {}, None)
        self.assertEqual(open_seeker._key(open_slow), open_seeker._key(open_fast))

    def test_periodic_restless_body_adds_local_phase_while_one_way_drop_does_not(self):
        class MixedIdleGame:
            frame = 0

            def step(self, frames, keys):
                self.frame += frames
                # Body 1 oscillates back and forth along X; body 2 drops once and stops.
                phase = math.sin(self.frame * 2 * math.pi / 90.0)
                return SimpleNamespace(bodies={
                    1: ('P_Modul_26_Sack', (20.0 + 5.0 * phase, 4.0, 2.0)),
                    2: ('Plate', (40.0, -2.0 if self.frame >= 300 else 0.0, 2.0)),
                })

            def close(self):
                pass

        guide = Guide(ground((0, 60, 0, 6, 0.0)), (58.5, 0.0, 2.5))
        guide.start_from((1.5, 2.0, 2.5), 'Wood')
        seeker = Seeker.__new__(Seeker)
        seeker.began = {
            1: ('P_Modul_26_Sack', (20.0, 4.0, 2.0)),
            2: ('Plate', (40.0, 0.0, 2.0)),
        }
        seeker.began_turns, seeker.parts, seeker.switches, seeker.pushers = {}, {}, {}, {}
        seeker.late, seeker.racing, seeker.trafos = set(), False, []
        seeker.guide = seeker.base = guide
        seeker.root_sim = SimpleNamespace(fork=MixedIdleGame, state=SimpleNamespace(bodies={}))

        seeker.restless = seeker._restless()
        self.assertEqual(seeker.restless, {1, 2})
        self.assertIn(1, seeker.oscillators)
        self.assertNotIn(2, seeker.oscillators)

        # Near the swinging sack: opposite swing extremes get distinct archive keys.
        near_left = State(
            100, 0, 0, False, 'Wood', (14.5, 2.0, 2.5), (0.0, 0.0, 0.0),
            {1: ('P_Modul_26_Sack', (15.5, 4.0, 2.0))}, None,
        )
        near_right = State(
            145, 0, 0, False, 'Wood', (14.5, 2.0, 2.5), (0.0, 0.0, 0.0),
            {1: ('P_Modul_26_Sack', (24.5, 4.0, 2.0))}, None,
        )
        self.assertNotEqual(seeker._key(near_left), seeker._key(near_right))

        # Far from the sack: phase is omitted so distant cells do not multiply.
        far_left = State(
            100, 0, 0, False, 'Wood', (52.5, 2.0, 2.5), (0.0, 0.0, 0.0),
            {1: ('P_Modul_26_Sack', (15.5, 4.0, 2.0))}, None,
        )
        far_right = State(
            145, 0, 0, False, 'Wood', (52.5, 2.0, 2.5), (0.0, 0.0, 0.0),
            {1: ('P_Modul_26_Sack', (24.5, 4.0, 2.0))}, None,
        )
        self.assertEqual(seeker._key(far_left), seeker._key(far_right))

    def test_unreachable_bridge_return_rejects_air_gap_and_synthetic_breaks(self):
        # Two islands separated by a 6-cell gap: within OFF_GROUND=12, no supported floor route.
        ways = Ways(ground((0, 6, 0, 4, 0.0), (12, 18, 0, 4, 0.0))).supported_routes()
        guide = Guide(ways, (15.5, 0.0, 1.5))
        state = State(0, 0, 0, False, 'Stone', (4.5, 2.0, 1.5), (0.0, 0.0, 0.0), {}, None)
        guide.start_from(state.at, state.ball)
        seeker = SimpleNamespace(
            root=SimpleNamespace(left=guide.remaining(state.at, state.ball)),
            becoming=lambda s: s.ball,
        )
        self.assertLess(seeker.root.left, NOWHERE)
        self.assertTrue(Solver._unreachable_return(seeker, guide, state))

        # Connected supported floor route is accepted.
        connected = Ways(ground((0, 18, 0, 4, 0.0))).supported_routes()
        ok_guide = Guide(connected, (15.5, 0.0, 1.5))
        ok_guide.start_from(state.at, state.ball)
        ok_seeker = SimpleNamespace(
            root=SimpleNamespace(left=ok_guide.remaining(state.at, state.ball)),
            becoming=lambda s: s.ball,
        )
        self.assertFalse(Solver._unreachable_return(ok_seeker, ok_guide, state))

    def test_wait_crossings_generates_timed_wait_points_for_oscillator_on_path(self):
        guide = Guide(ground((0, 40, 0, 6, 0.0)), (38.5, 0.0, 2.5))
        guide.start_from((1.5, 2.0, 2.5), 'Wood')
        seeker = Seeker.__new__(Seeker)
        seeker.guide = seeker.base = guide
        seeker.began = {7: ('P_Modul_26_Sack', (20.0, 4.0, 2.5))}
        seeker.trafos = []
        seeker.oscillators = {7: ((20.0, 4.0, 2.5), (0.0, 0.0, 1.0), 5.0)}

        state = State(0, 0, 0, False, 'Wood', (8.5, 2.0, 2.5), (0.0, 0.0, 0.0), {}, None)
        crossings = seeker.wait_crossings(state)
        self.assertEqual(len(crossings), 2)
        for _, (command,) in crossings:
            pts = parse(command.split(' ', 3)[3])
            self.assertEqual(len(pts), 2)
            self.assertIsNotNone(pts[0].wait)
            self.assertEqual(pts[0].wait[0], 'P_Modul_26_Sack')
            self.assertLess(pts[0].x, 20.0)
            self.assertGreater(pts[1].x, 20.0)
            self.assertEqual(pts[1].hold, -1)

        # Oscillator far off the path produces no wait crossing.
        seeker.oscillators = {7: ((20.0, 4.0, 40.0), (0.0, 0.0, 1.0), 5.0)}
        self.assertEqual(seeker.wait_crossings(state), [])

    def test_let_go_preserves_sparse_ancestor_anchors(self):
        from ballance.autoplay.seek import ANCHOR_EVERY, LIVE, Node

        class DummySim:
            def __init__(self):
                self.closed = False

            def close(self):
                self.closed = True

        seeker = Seeker.__new__(Seeker)
        seeker.racing, seeker.greed, seeker.best = False, 2.5, None
        root_state = State(0, 0, 0, False, 'Wood', (0.0, 2.0, 0.0), (0.0, 0.0, 0.0), {}, None)
        seeker.root = Node(None, 'start', (), root_state, (0, 0, 0, 'Wood', frozenset()), 100.0, DummySim(), depth=0)
        seeker.nodes = {seeker.root.key: seeker.root}

        # Build a chain where an anchor node at depth=ANCHOR_EVERY has worse worth than leaves,
        # but is an ancestor of a top-ranked frontier node.
        parent = seeker.root
        anchor = None
        for d in range(1, ANCHOR_EVERY + 2):
            st = State(d * 10, 0, 0, False, 'Wood', (float(d), 2.0, 0.0), (0.0, 0.0, 0.0), {}, None)
            # Give the anchor a large left cost so it sits in the bottom quarter by worth,
            # while its child has the very best worth.
            left = 999.0 if d == ANCHOR_EVERY else (1.0 if d == ANCHOR_EVERY + 1 else 50.0)
            node = Node(parent, 'go', (), st, (d, 0, 0, 'Wood', frozenset()), left, DummySim(), depth=d)
            seeker.nodes[node.key] = node
            if d == ANCHOR_EVERY:
                anchor = node
            parent = node

        for k in range(LIVE + 20):
            st = State(10 + k, 0, 0, False, 'Wood', (100.0 + k, 2.0, 0.0), (0.0, 0.0, 0.0), {}, None)
            node = Node(seeker.root, 'leaf', (), st, (100 + k, 0, 0, 'Wood', frozenset()), 100.0 + k, DummySim(), depth=1)
            seeker.nodes[node.key] = node

        seeker._let_go()
        self.assertIsNotNone(anchor.sim)

    def test_filter_on_route_skips_off_route_mechanism_when_floor_is_clear(self):
        clear_ways = Ways(ground((0, 30, 0, 4, 0.0)))
        solver = Solver.__new__(Solver)
        solver.goals = ['PC_TwoFlames_01']
        solver.ground = SimpleNamespace(marks={'PC_TwoFlames_01': (28.5, 0.0, 1.5)})
        solver.guide = lambda sector, there: Guide(clear_ways, (28.5, 0.0, 1.5))

        start = State(0, 0, 0, False, 'Wood', (1.5, 2.0, 1.5), (0.0, 0.0, 0.0), {}, None)
        off_route = SlidePusher(Pusher('far', (0.0, 1.0)), 1, (15.0, 0.0, 40.0))
        on_route = SlidePusher(Pusher('near', (0.0, 1.0)), 2, (15.0, 0.0, 2.0))

        kept_m, kept_s = solver._filter_on_route(1, start, start, [off_route, on_route], [])
        self.assertEqual(kept_m, [on_route])
        self.assertEqual(kept_s, [])

    def test_portfolio_skips_direct_search_when_no_mechanisms_pending(self):
        from collections import deque
        from ballance.autoplay.solve import _Attempt

        start = State(0, 0, 0, False, 'Wood', (1.5, 2.0, 1.5), (0.0, 0.0, 0.0), {}, None)
        sim = SimpleNamespace(state=start)
        fake_ways = SimpleNamespace(terrain_search=False, blockers=set())
        fake_seeker = SimpleNamespace(
            root=SimpleNamespace(left=10.0),
            base=SimpleNamespace(ways=fake_ways),
            nodes={'k': SimpleNamespace(left=10.0)},
            tries=10,
            seed=1,
            close=lambda: None,
        )

        # Case 1: no pending mechanisms -> _try_direct must NOT be called.
        direct_calls = []
        rolling_calls = []
        solver = Solver.__new__(Solver)
        solver.log = lambda *_: None
        solver._pending_mechanisms = lambda sector, there, st: (deque(), [], [])
        solver._direct_route_possible = lambda sector, there, st: True
        solver._try_direct = lambda *a, **kw: direct_calls.append(a) or None
        solver._try_mechanisms = lambda *a, **kw: None
        solver._try_momentum = lambda *a, **kw: None
        solver._seeker = lambda *a, **kw: fake_seeker
        solver._seek_in_turn = lambda seekers, budget: (None, None)
        solver._retry_rolling = lambda *a, **kw: rolling_calls.append(a) or None
        solver._retry_checkpoint = lambda *a, **kw: None

        attempt = solver._portfolio(1, start, sim, tries=2000, seeds=1, at_checkpoint=True)
        self.assertIsNone(attempt.goal)
        self.assertEqual(direct_calls, [])
        self.assertEqual(len(rolling_calls), 1)

        # Case 2: pending mechanism + direct possible -> _try_direct runs once,
        # and if it returns None, _retry_rolling is NOT duplicated in the fallback loop.
        mech = SlidePusher(Pusher('p', (0.0, 1.0)), 1, (10.0, 0.0, 1.5))
        solver._pending_mechanisms = lambda sector, there, st: (deque([mech]), [], [])
        direct_calls.clear()
        rolling_calls.clear()
        solver._portfolio(1, start, sim, tries=2000, seeds=1, at_checkpoint=True)
        self.assertEqual(len(direct_calls), 1)
        self.assertEqual(rolling_calls, [])

        # Case 3: direct succeeds -> returns immediately without calling _try_mechanisms.
        mech_calls = []
        win = _Attempt(fake_seeker, SimpleNamespace(state=start))
        solver._try_direct = lambda *a, **kw: win
        solver._try_mechanisms = lambda *a, **kw: mech_calls.append(a) or None
        res = solver._portfolio(1, start, sim, tries=2000, seeds=1, at_checkpoint=True)
        self.assertIs(res, win)
        self.assertEqual(mech_calls, [])

    def test_seek_survives_child_eof_without_aborting_search(self):
        guide = Guide(ground((0, 20, 0, 4, 0.0)), (18.5, 0.0, 1.5))
        root_state = State(0, 0, 0, False, 'Wood', (1.5, 2.0, 1.5), (0.0, 0.0, 0.0), {}, None)
        closed = []

        class FlakySim:
            def __init__(self, state, mode='root'):
                self.state = state
                self.stdout = None
                self.mode = mode
                self.cmd = ''

            def fork(self):
                return FlakySim(self.state, mode='child')

            def send(self, command):
                self.cmd = command
                if command == 'crash_send':
                    raise BrokenPipeError('pipe broken')
                if command == 'win':
                    self.state = State(
                        20, 0, 1, False, 'Wood', (18.5, 2.0, 1.5), (0.0, 0.0, 0.0), {}, None,
                    )

            def receive(self):
                if self.cmd == 'crash_eof':
                    raise RuntimeError('the game ended')
                return self.state

            def close(self):
                closed.append(self.cmd)

        seeker = Seeker(guide, FlakySim(root_state), log=lambda *_: None, restless=set(), oscillators={})
        seeker.options = lambda node: [
            ('eof', ('crash_eof',), 0.0, '', ()),
            ('pipe', ('crash_send',), 0.0, '', ()),
            ('good', ('win',), 0.0, '', ()),
        ]
        goal = seeker.seek(tries=10)
        self.assertIsNotNone(goal)
        self.assertEqual(goal.label, 'good')
        self.assertEqual(seeker.root.came.get('crashed'), 2)
        self.assertIn('crash_eof', closed)
        self.assertIn('crash_send', closed)

    def test_narrow_rail_prioritizes_careful_options_and_anchors_centerline(self):
        # Approach pad (0..4, 0..5) leading onto a 1-cell narrow rail (4..30, z=2).
        terrain = ground((0, 4, 0, 5, 0.0), (4, 30, 2, 3, 0.0))
        for i in range(4, 30):
            terrain.rails.add((i, 2, 0.0))
        guide = Guide(terrain, (28.5, 0.0, 2.5))
        fast_state = State(0, 0, 0, False, 'Stone', (2.5, 2.0, 2.5), (0.35, 0.0, 0.0), {}, None)
        guide.start_from(fast_state.at, fast_state.ball)

        class StubSim:
            def __init__(self, state):
                self.state = state

            def close(self):
                pass

        seeker = Seeker(guide, StubSim(fast_state), log=lambda *_: None, restless=set(), oscillators={})
        self.assertTrue(seeker._narrow_ahead(fast_state))
        opts = seeker.options(seeker.root)
        opt_labels = [o[0] for o in opts]
        self.assertEqual(opt_labels[:3], ['careful 32', 'careful 16', 'careful 8'])
        self.assertIn('careful 24 slow', opt_labels)

        # Careful guided command on a straight rail anchors way[0] as points[0]
        # so C cross-track locking (i > 0) is active on the first segment.
        cmd, _ = seeker.guided(
            State(0, 0, 0, False, 'Stone', (6.5, 2.0, 2.5), (0.1, 0.0, 0.0), {}, None),
            16, careful=True,
        )
        parts = cmd.split(' ', 3)
        pass_count = int(parts[2])
        pts = parse(parts[3])
        active_pts = pts[:-pass_count] if pass_count else pts
        self.assertGreaterEqual(len(active_pts), 2)
        self.assertAlmostEqual(active_pts[0].x, 6.5, places=1)
        self.assertAlmostEqual(active_pts[0].z, 2.5, places=1)
        self.assertTrue(all(p.precision for p in pts))

        # Wide open floor does not trigger narrow prioritization.
        open_guide = Guide(ground((0, 40, 0, 10, 0.0)), (38.5, 0.0, 5.5))
        open_state = State(0, 0, 0, False, 'Wood', (2.5, 2.0, 5.5), (0.35, 0.0, 0.0), {}, None)
        open_seeker = Seeker(
            open_guide, StubSim(open_state), log=lambda *_: None, restless=set(), oscillators={},
        )
        self.assertFalse(open_seeker._narrow_ahead(open_state))
        open_labels = [o[0] for o in open_seeker.options(open_seeker.root)]
        self.assertEqual(open_labels[:4], ['go 32', 'go 16', 'go 8', 'rush 16'])

    def test_guarded_rail_pushes_toward_the_high_side_until_the_exit(self):
        # A straight single rail with a high guide on one side, followed by
        # a turn toward that side. Mirror it to exercise either steering sign.
        for side in (-1, 1):
            floor = ground((0, 6, -2, 3, 0), (6, 24, 0, 1, 0), (24, 30, -8, 9, 0))
            for i in range(6, 24):
                floor.rails.add((i, 0, 0.0))
                floor.layers[i, side * 2] = [4.0]
                floor.rails.add((i, side * 2, 4.0))
            guide = Guide(floor, (25.5, 0.0, 0.5 + side * 7))
            state = State(0, 0, 0, False, 'Wood', (1.5, 2.0, 0.5), (0., 0., 0.), {}, None)
            seeker = Seeker(guide, SimpleNamespace(state=state), restless=set(), oscillators={})
            options = seeker.options(seeker.root)
            crossings = [seq for label, seq, *_ in options if label == 'brace rail']
            self.assertEqual(len(crossings), 1)
            start, end = parse(crossings[0][0].split(' ', 3)[3])
            self.assertLess(start.x, 6)
            self.assertGreater(end.x, 24)
            self.assertGreater((end.z - start.z) * side, 2)
            self.assertEqual((start.hold, end.hold), (-1, -1))
            self.assertIn('careful 16', [opt[0] for opt in options])
            # A break in the guard would send the ball off the side.
            floor.rails.remove((15, side * 2, 4.0))
            self.assertNotIn('brace rail', [opt[0] for opt in seeker.options(seeker.root)])

    def test_seesaw_bridges_connect_high_end_one_way_to_far_floor(self):
        # Low floor (0..6), tilted seesaw (6..18, y=0.5..3.8), 2-cell gap (18..20), far floor (20..26).
        terrain = ground((0, 6, 0, 5, 0.0), (20, 26, 0, 5, 0.0))
        on_top = {}
        name = 'P_Modul_30_01:P_Modul_30_Wippe'
        for i in range(6, 18):
            h = 0.5 + (i - 6) * 0.3
            for j in range(1, 4):
                terrain.layers.setdefault((i, j), []).append(h)
                on_top[(i, j, len(terrain.layers[(i, j)]) - 1)] = name
        ways = Ways(terrain, on_top=on_top)

        # Forward (low end -> high end -> tips down to far floor): smooth ride route, no flight.
        fwd = Guide(ways, (23.5, 0.0, 2.5))
        start_low = (3.5, 2.0, 2.5)
        fwd.start_from(start_low, 'Wood')
        self.assertLess(fwd.remaining(start_low, 'Wood'), 60.0)
        fwd_kinds = [ways.kinds[k] for _, _, _, k in fwd.steps(start_low, 'Wood', 40.0)]
        self.assertIn(('ride', 'P_Modul_30_Wippe'), fwd_kinds)
        self.assertFalse(any(k[0] == 'flight' for k in fwd_kinds))

        # Reverse (far floor -> tilted high end): no one-way seesaw bridge back up,
        # so Guide must fall back to an expensive unknown/flight break.
        rev = Guide(ways, (3.5, 0.0, 2.5))
        start_far = (23.5, 2.0, 2.5)
        rev.start_from(start_far, 'Wood')
        rev_kinds = [ways.kinds[k] for _, _, _, k in rev.steps(start_far, 'Wood', 40.0)]
        self.assertGreater(rev.remaining(start_far, 'Wood'), fwd.remaining(start_low, 'Wood') + 30.0)
        self.assertTrue(any(k[0] in ('unknown', 'flight') for k in rev_kinds))

        # Seeker offers steady seesaw crossing on turn 0 and does not freeze-settle while riding it.
        class StubSim:
            def __init__(self, state):
                self.state = state

            def close(self):
                pass

        wippe_part = SimpleNamespace(
            name=name,
            triangles=[SimpleNamespace(points=[(0.0, 0.0, 0.0), (1.0, 0.0, 0.0), (0.0, 0.0, 1.0)])],
        )
        st0 = State(0, 0, 0, False, 'Wood', start_low, (0.0, 0.0, 0.0), {9: ('P_Modul_30_Wippe', (12.0, 2.0, 2.5))}, None, {9: (1, 0, 0, 0, 1, 0, 0, 0, 1)})
        seeker = Seeker(fwd, StubSim(st0), log=lambda *_: None, parts={9: wippe_part}, restless=set(), oscillators={})
        opt_labels = [o[0] for o in seeker.options(seeker.root)]
        self.assertIn('seesaw 28', opt_labels)
        self.assertIn('seesaw 24 go', opt_labels)

        before = State(10, 0, 0, False, 'Wood', (12.0, 4.0, 2.5), (0.1, 0.0, 0.0), {9: ('P_Modul_30_Wippe', (12.0, 2.0, 2.5))}, None, {9: (0.98, 0.17, 0, -0.17, 0.98, 0, 0, 0, 1)})
        after = State(20, 0, 0, False, 'Wood', (13.0, 4.0, 2.5), (0.1, 0.0, 0.0), {9: ('P_Modul_30_Wippe', (12.0, 2.0, 2.5))}, None, {9: (0.98, -0.17, 0, 0.17, 0.98, 0, 0, 0, 1)})
        self.assertFalse(seeker._stirring(before, after))

    def test_supported_routes_allow_steps_for_recessed_pusher_return(self):
        # Recessed lower lane (0..14) stepping up via 1.1-unit steps (14..18) to upper corridor (18..26).
        terrain = ground((0, 14, 0, 4, -2.2), (14, 18, 0, 4, -1.1), (18, 26, 0, 4, 0.0))
        ways = Ways(terrain)
        start, goal = (2.5, -0.2, 1.5), (24.5, 0.0, 1.5)
        strict_ways = ways.supported_routes()
        strict = Guide(strict_ways, goal)
        strict.start_from(start, 'Wood')
        strict_kinds = [strict_ways.kinds[k] for _, _, _, k in strict.steps(start, 'Wood', 40.0)]
        self.assertTrue(any(k[0] == 'unknown' for k in strict_kinds))

        stepped_ways = ways.supported_routes(allow_steps=True)
        stepped = Guide(stepped_ways, goal)
        stepped.start_from(start, 'Wood')
        stepped_kinds = [stepped_ways.kinds[k] for _, _, _, k in stepped.steps(start, 'Wood', 40.0)]
        self.assertTrue(
            any((k[2][0] if k[0] == 'grade' else k[0]) == 'climb' for k in stepped_kinds)
        )
        self.assertFalse(any(k[0] == 'unknown' for k in stepped_kinds))

    def test_pushes_handles_sloped_approach_and_rams_loose_blocker_on_turn_zero(self):
        # Ramp rising from x=0 (y=-3.0) to x=10 (y=0.0), flat corridor x=10..24 blocked across full width at x=12.
        terrain = ground((10, 24, 0, 3, 0.0))
        for i in range(0, 10):
            h = -3.0 + i * 0.3
            for j in range(0, 3):
                terrain.layers[(i, j)] = [h]
        in_way = {(i, j, 0): 'P_Ball_Stone_01:P_Ball_Stone_MF' for i in range(11, 14) for j in range(0, 3)}
        ways = Ways(terrain, in_way=in_way)
        guide = Guide(ways, (22.5, 0.0, 1.5))
        st = State(
            0, 0, 0, False, 'Stone', (5.5, 0.7, 1.5), (0.0, 0.0, 0.0),
            {7: ('P_Ball_Stone_MF', (12.5, 2.0, 1.5))}, None,
        )
        guide.start_from(st.at, st.ball)

        class StubSim:
            def __init__(self, state):
                self.state = state

            def close(self):
                pass

        seeker = Seeker(guide, StubSim(st), log=lambda *_: None, restless=set(), oscillators={})
        self.assertTrue(seeker._blocker_ahead(st))
        labels_out = [o[0] for o in seeker.options(seeker.root)]
        self.assertTrue(any(lbl.startswith('ram P_Ball_Stone_MF#7 +1+0') for lbl in labels_out))
        self.assertTrue(any(lbl.startswith('push P_Ball_Stone_MF#7 +1+0') for lbl in labels_out))

    def test_async_seek_truncates_multi_command_sequence_on_early_arrival(self):
        guide = Guide(ground((0, 20, 0, 4, 0.0)), (18.5, 0.0, 1.5))
        root_state = State(0, 0, 0, False, 'Wood', (1.5, 2.0, 1.5), (0.0, 0.0, 0.0), {}, None)

        class SeqSim:
            def __init__(self, state):
                self.state = state
                self.stdout = None
                self.sent = []

            def fork(self):
                return SeqSim(self.state)

            def step(self, frames, keys):
                return self.state

            def send(self, command):
                self.sent.append(command)
                if command == 'cmd1':
                    self.state = State(
                        20, 0, 1, False, 'Wood', (18.5, 2.0, 1.5), (0.0, 0.0, 0.0), {}, None,
                    )

            def receive(self):
                return self.state

            def close(self):
                pass

        seeker = Seeker(guide, SeqSim(root_state), log=lambda *_: None, restless=set(), oscillators={})
        seeker.options = lambda node: [('multi', ('cmd1', 'cmd2', 'cmd3'), 0.0, '', ())]
        goal = seeker.seek(tries=5)
        self.assertIsNotNone(goal)
        self.assertEqual(goal.commands, ('cmd1',))

    @unittest.skipUnless(hasattr(os, 'mkfifo'), 'requires POSIX mkfifo')
    def test_selector_reads_unlinked_fifo_with_large_payload(self):
        import threading
        import time

        with TemporaryDirectory() as folder:
            fifo = Path(folder) / 'resp.out'
            os.mkfifo(fifo)
            payload = ('{"x":"' + 'a' * 20000 + '"}\n').encode('utf-8')
            go = threading.Event()
            writer_fd = [None]

            def open_writer():
                fd = os.open(fifo, os.O_WRONLY)
                writer_fd[0] = fd
                go.wait()
                time.sleep(0.05)  # write after reader is already blocked in _wait_fds
                os.write(fd, payload)

            t = threading.Thread(target=open_writer, daemon=True)
            t.start()
            with open(fifo, 'r', encoding='utf-8') as reader:
                os.unlink(fifo)
                go.set()
                ready = Seeker._wait_fds([reader.fileno()], timeout=2.0)
                self.assertEqual(ready, [reader.fileno()])
                line = reader.readline()
                self.assertEqual(len(line), len(payload))
            t.join(timeout=2.0)
            if writer_fd[0] is not None:
                os.close(writer_fd[0])


@unittest.skipUnless(
    os.environ.get('NMO_TEST_PHYSICS') == '1'
    and all(os.environ.get(key) for key in ('BALLANCE', 'NMO_TEST_CLI')),
    'requires the native Ballance simulation and level assets',
)
class MechanismPhysicsTests(unittest.TestCase):
    def test_search_continues_from_an_open_bridge_switch(self):
        level, sector = 7, 1
        game, nmo = Path(os.environ['BALLANCE']), Nmo(os.environ['NMO_TEST_CLI'])
        with TemporaryDirectory() as folder:
            work = Path(folder)
            solver = Solver(nmo, game, level, work, log=lambda _: None)
            with closing(Sim.start(nmo, game, level, work, ball=retail_start_ball(level))) as sim:
                solver._terrain_search = solver._needs_material_change(sector, sim)
                there = solver._bodies(sim)
                attempt = solver._try_mechanisms(sector, there, sim, tries=4000, at_checkpoint=False)
                self.assertIsNotNone(attempt, 'opening the bridge must lead to the checkpoint')
                with closing(attempt):
                    self.assertEqual(attempt.goal.state.checkpoints, sim.state.checkpoints + 1)
                    self.assertEqual(attempt.goal.state.deaths, 0)


class GroundTests(unittest.TestCase):
    def test_a_ridge_is_kept_as_a_beam_and_a_skirt_is_not(self):
        layers, faces = {}, {}
        for j in range(0, 12):  # a rail by itself, level, nothing either side of it
            layers[(5, j)], faces[(5, j)] = [5.0], [0.0]
        for i in range(20, 26):  # a floor, and the rests just off its edge, falling away
            for j in range(0, 6):
                layers[(i, j)], faces[(i, j)] = [0.0], [1.0]
            layers[(i, 6)], faces[(i, 6)] = [-0.6], [0.0]
        beams = set()
        kept = _holding(layers, faces, beams)
        self.assertIn((5, 6), kept)
        self.assertIn((5, 6, 5.0), beams)
        self.assertNotIn((22, 6), kept)
        self.assertIn((22, 3), kept)
        self.assertFalse(any(b[0] >= 20 for b in beams))


class PartTests(unittest.TestCase):
    def test_moved_support_joins_a_narrow_seam_without_changing_the_base(self):
        ways = Ways(ground((0, 10, 0, 4, 0), (22, 32, 0, 4, 0)))
        plank = np.array([
            [(9.0, 0.0, 0.0), (21.0, 0.0, 4.0), (21.0, 0.0, 0.0)],
            [(9.0, 0.0, 0.0), (9.0, 0.0, 4.0), (21.0, 0.0, 4.0)],
        ])
        laid = ways.with_parts(set(), [('Bridge', plank)])
        goal, start = (30.5, 0.0, 1.5), (1.5, 2.0, 1.5)
        self.assertNotIn((21, 1), ways.ground.layers)
        self.assertIn((21, 1), laid.ground.layers)
        self.assertGreater(Guide(ways, goal).remaining(start, 'Wood'), NOWHERE)
        self.assertLess(Guide(laid, goal).remaining(start, 'Wood'), 40.0)

    def test_moving_a_blocker_discards_launches_from_its_old_position(self):
        terrain = ground((0, 10, 0, 4, 0), (15, 30, 0, 4, 0))
        name = 'MovablePlank'
        blocked = {(9, j, 0): name for j in range(4)}
        terrain.layers[(9, 1)].append(8.0)
        ways = Ways(terrain, in_way=blocked, on_top={(9, 1, 1): name})
        launch = ('blocked launch', name)
        self.assertTrue(any(ways.kinds[k] == launch for edges in ways.back.values()
                            for _, _, k in edges))

        moved = ways.with_parts({name}, [])

        self.assertFalse(any(moved.kinds[k] == launch for edges in moved.back.values()
                             for _, _, k in edges))
        self.assertTrue(moved.flights)

    def test_a_part_lying_over_a_gap_is_a_way_across_it(self):
        terrain = ground((0, 10, 0, 4, 0), (22, 32, 0, 4, 0))
        ways = Ways(terrain)
        goal, start = (30.5, 0.0, 1.5), (1.5, 2.0, 1.5)
        self.assertGreater(Guide(ways, goal).remaining(start, 'Wood'), NOWHERE)
        plank = np.array([
            [(9.0, 0.0, 0.0), (23.0, 0.0, 0.0), (23.0, 0.0, 4.0)],
            [(9.0, 0.0, 0.0), (23.0, 0.0, 4.0), (9.0, 0.0, 4.0)],
        ])
        name = 'P_Modul_25_01:P_Modul_25_Bridge'
        laid = ways.with_parts({name}, [(name, plank)])
        guide = Guide(laid, goal)
        self.assertLess(guide.remaining(start, 'Wood'), 60)
        kinds = {laid.kinds[kind] for _, _, _, kind in guide.steps(start, 'Wood', 60)}
        self.assertIn(('ride', 'P_Modul_25_Bridge'), kinds)
        self.assertEqual(Guide(ways, goal).remaining(start, 'Wood') > NOWHERE, True)

    def test_parts_of_one_kind_are_told_by_their_kind(self):
        self.assertEqual(part_kind('P_Modul_29_01:P_Modul_29_Platte07'), 'P_Modul_29_Platte')


class RefineAndLearnTests(unittest.TestCase):
    def test_state_parses_camera_and_keys(self):
        import json
        from ballance.runtime.control import read_state as _state

        raw = json.dumps({
            'frame': 42,
            'gameplay': {'deaths': 0, 'checkpoints': 0, 'finished': False},
            'ball': {'name': 'Ball_Wood', 'position': [1.0, 2.0, 3.0], 'velocity': [0.1, 0.0, 0.2]},
            'camera': [0.0, 1.0, 1.0, 0.0],
            'keys': 5,
        })
        st = _state(raw)
        self.assertEqual(st.camera, (0.0, 1.0, 1.0, 0.0))
        self.assertEqual(st.keys, 5)

        legacy = json.dumps({
            'frame': 43,
            'gameplay': {'deaths': 0, 'checkpoints': 0, 'finished': False},
            'ball': {'name': 'Ball_Wood', 'position': [1.0, 2.0, 3.0], 'velocity': [0.0, 0.0, 0.0]},
        })
        st2 = _state(legacy)
        self.assertIsNone(st2.camera)
        self.assertEqual(st2.keys, 0)

    def test_find_stretches_absorbs_grounded_idle_settle_between_plain_commands(self):
        from ballance.autoplay.refine import find_stretches

        cmds = [
            'steer 200 2 10,0;20,0',
            'step 30 0',
            'steer 200 2 30,0;40,0',
            'step 30 0',
            'steer 120 0 42,0',
        ]
        # Grounded idle settle between two plain steers merges into one stretch;
        # an idle settle before a non-plain stop steer stays outside.
        self.assertEqual(find_stretches(cmds, [False, True, False, True, False]), {0: 3})
        # Non-absorbable idle settle (e.g. during trafo) keeps the stretches split.
        self.assertEqual(find_stretches(cmds, [False, False, False, False, False]), {0: 1, 2: 3})

    def test_refiner_terminal_score_penalizes_exit_pose_and_velocity_mismatch(self):
        from ballance.autoplay.refine import Refiner
        from ballance.runtime.control import Probe

        refiner = Refiner(lambda **_: None, [], Path('.'), log=lambda *_: None)
        refiner.road = [(float(i * 2), 2.0, 0.0) for i in range(40)]
        target_at = (40.0, 2.0, 0.0)
        target_vel = (0.3, 0.0, 0.0)
        aligned = Probe(1, 200, 0, 0, False, (40.2, 2.0, 0.1), 0.3, (0.3, 0.0, 0.0))
        misaligned = Probe(5, 200, 0, 0, False, (41.0, 2.0, 4.5), 0.6, (0.2, 0.0, 0.55))
        s_ok = refiner._score_probe(aligned, 16.0, 20.0, target_at, target_vel, False, False)
        s_bad = refiner._score_probe(misaligned, 16.0, 20.0, target_at, target_vel, False, False)
        self.assertGreater(s_ok, s_bad)

    def test_refiner_arrives_many_runs_lockstep_and_stops_on_death(self):
        from ballance.autoplay.refine import Refiner

        sent_counts: list[int] = []
        max_inflight = [0]

        class LockstepSim:
            def __init__(self, deaths=0, fin=False):
                self.state = State(0, deaths, 0, fin, 'Wood', (0.0, 2.0, 0.0), (0.0, 0.0, 0.0), {}, None)
                self.inflight = 0
                self.sent = 0

            def fork(self):
                return LockstepSim(self.state.deaths, self.state.finished)

            def send(self, cmd: str):
                self.inflight += 1
                self.sent += 1
                max_inflight[0] = max(max_inflight[0], self.inflight)
                if cmd == 'die':
                    self.state = State(10, 1, 0, False, 'Wood', (0.0, -20.0, 0.0), (0.0, 0.0, 0.0), {}, None)
                elif cmd == 'win':
                    self.state = State(25, 0, 0, True, 'Wood', (10.0, 2.0, 0.0), (0.0, 0.0, 0.0), {}, None)

            def receive(self) -> State:
                self.inflight -= 1
                return self.state

            def close(self):
                sent_counts.append(self.sent)

        refiner = Refiner(lambda **_: None, [], Path('.'), log=lambda *_: None)
        res = refiner._arrives_many(
            LockstepSim(),
            [['die'] + ['noop'] * 50, ['noop', 'win'] + ['noop'] * 50],
        )
        self.assertEqual(res, [None, 25])
        self.assertEqual(max_inflight[0], 1)
        self.assertEqual(sorted(sent_counts), [1, 2])

    def test_refiner_seam_bridge_reconnects_when_direct_handoff_fails(self):
        from ballance.autoplay.refine import Refiner
        from ballance.runtime.control import Probe, UP

        class SeamSim:
            def rebase(self):
                pass

            def __init__(self, frame=0, x=0.0, z=0.0, deaths=0, finished=False, aligned=True,
                         trace: Path | None = None):
                self.state = State(frame, deaths, 0, finished, 'Wood', (x, 2.0, z), (0.3, 0.0, 0.0), {}, None)
                self.aligned = aligned
                self.trace = trace
                self._queue: list[State] = []
                self._rows: list[tuple[int, float, float, float]] = [(frame, x, 2.0, z)]

            def fork(self):
                s = SeamSim(
                    self.state.frame, self.state.at[0], self.state.at[2],
                    self.state.deaths, self.state.finished, self.aligned,
                )
                return s

            def _apply(self, cmd: str) -> State:
                f = self.state.frame
                x, y, z = self.state.at
                d, fin = self.state.deaths, self.state.finished
                if cmd == 'steer 200 2 30,0;50,0':
                    for step in range(1, 101):
                        self._rows.append((f + step, x + 0.3 * step, y, 0.0))
                    f, x, z, self.aligned = f + 100, 30.0, 0.0, True
                elif cmd.startswith('step '):
                    _, cnt, mask = cmd.split()
                    cnt, mask = int(cnt), int(mask)
                    dx = 0.6 * cnt if mask == UP else 0.25 * cnt
                    # Fast key drifts off centerline (z=3.0) so direct handoff fails.
                    z = 3.0 if mask == UP else 0.0
                    f, x, self.aligned = f + cnt, x + dx, (abs(z) < 0.5)
                elif cmd.startswith('steer ') and '30.00,0.00' in cmd:
                    # Seam bridge pulls the ball back onto (30, 0) in 12 frames.
                    f, x, z, self.aligned = f + 12, 30.0, 0.0, True
                elif cmd == 'steer 120 0 50,0':
                    if self.aligned and x >= 26.0:
                        for step in range(1, 51):
                            self._rows.append((f + step, x + 0.4 * step, y, 0.0))
                        f, x, fin = f + 50, 50.0, True
                    else:
                        f, d = f + 10, d + 1
                self.state = State(f, d, 0, fin, 'Wood', (x, y, z), (0.3, 0.0, 0.0), {}, None)
                return self.state

            def run(self, cmd: str) -> State:
                return self._apply(cmd)

            def send(self, cmd: str) -> None:
                self._queue.append(self._apply(cmd))

            def send_step(self, frames: int, keys: int = 0) -> None:
                self.send(f'step {frames} {keys}')

            def receive(self) -> State:
                return self._queue.pop(0)

            def step(self, frames: int, keys: int) -> State:
                return self._apply(f'step {frames} {keys}')

            def probe(self, hold: int, after: int, keys: tuple[int, ...], points: str):
                x, y, z = self.state.at
                return [
                    Probe(
                        k, self.state.frame + hold + 20, 0, 0, False,
                        (x + (12.0 if k == UP else 4.0), y, 3.0 if k == UP else z),
                        0.6 if k == UP else 0.2, (0.6 if k == UP else 0.2, 0.0, 0.0),
                    )
                    for k in keys
                ]

            def close(self) -> None:
                if self.trace is not None:
                    lines = ['frame,id,name,' + ','.join(f'm{i}' for i in range(16))]
                    for fr, x, y, z in self._rows:
                        lines.append(f'{fr},1,Ball_Wood,1,0,0,0,0,1,0,0,0,0,1,0,{x},{y},{z},1')
                    self.trace.write_text('\n'.join(lines) + '\n', encoding='utf-8')

        with TemporaryDirectory() as folder:
            work = Path(folder)
            cmds = ['steer 200 2 30,0;50,0', 'steer 120 0 50,0']
            out, arrived = Refiner(lambda trace=None: SeamSim(trace=trace), cmds, work, log=lambda *_: None).run()
            self.assertIsNotNone(arrived)
            self.assertLess(arrived, 150)
            self.assertTrue(any('30.00,0.00' in c for c in out))

    def test_refiner_rollback_recovers_from_dead_end_mid_stretch(self):
        from ballance.autoplay.refine import Refiner
        from ballance.runtime.control import Probe, RIGHT, UP

        class DeadEndSim:
            def rebase(self):
                pass

            def __init__(self, frame=0, x=0.0, mode='safe', deaths=0, finished=False,
                         trace: Path | None = None):
                self.state = State(frame, deaths, 0, finished, 'Wood', (x, 2.0, 0.0), (0.3, 0.0, 0.0), {}, None)
                self.mode = mode
                self.trace = trace
                self._queue: list[State] = []
                self._rows: list[tuple[int, float, float, float]] = [(frame, x, 2.0, 0.0)]

            def fork(self):
                return DeadEndSim(
                    self.state.frame, self.state.at[0], self.mode,
                    self.state.deaths, self.state.finished,
                )

            def _apply(self, cmd: str) -> State:
                f = self.state.frame
                x, y, z = self.state.at
                d, fin = self.state.deaths, self.state.finished
                if cmd == 'steer 300 2 40,0;60,0':
                    for step in range(1, 141):
                        self._rows.append((f + step, x + 40.0 * step / 140.0, y, 0.0))
                    f, x, fin = f + 140, 40.0, True
                elif cmd.startswith('step '):
                    _, cnt, mask = cmd.split()
                    cnt, mask = int(cnt), int(mask)
                    if mask == UP:
                        self.mode = 'doomed'
                        x += 5.0
                    elif mask == RIGHT:
                        x += 4.5
                    else:
                        x += 1.0
                    f += cnt
                    if x >= 40.0 and self.mode != 'doomed':
                        fin = True
                self.state = State(f, d, 0, fin, 'Wood', (x, y, z), (0.4, 0.0, 0.0), {}, None)
                return self.state

            def run(self, cmd: str) -> State:
                return self._apply(cmd)

            def send(self, cmd: str) -> None:
                self._queue.append(self._apply(cmd))

            def send_step(self, frames: int, keys: int = 0) -> None:
                self.send(f'step {frames} {keys}')

            def receive(self) -> State:
                return self._queue.pop(0)

            def step(self, frames: int, keys: int) -> State:
                return self._apply(f'step {frames} {keys}')

            def probe(self, hold: int, after: int, keys: tuple[int, ...], points: str):
                x, y, z = self.state.at
                # Once in the doomed branch past x=12, every choice dies!
                if self.mode == 'doomed' and x >= 12.0:
                    return [
                        Probe(k, self.state.frame + hold, 1, 0, False, (x, -20.0, z), 0.0)
                        for k in keys
                    ]
                out = []
                rush_road = 'rush' in points
                for k in keys:
                    if k == UP:
                        # Looks greedily fastest on rush, but leads into the x>=12 dead end.
                        step_dx = 14.0 if rush_road else 6.0
                        out.append(Probe(k, self.state.frame + hold + 10, 0, 0, False, (x + step_dx, y, z), 0.6))
                    elif k == RIGHT:
                        nx = x + 10.0
                        out.append(Probe(k, self.state.frame + hold + 10, 0, 0, nx >= 40.0, (nx, y, z), 0.40))
                    else:
                        out.append(Probe(k, self.state.frame + hold + 10, 0, 0, False, (x + 2.0, y, z), 0.15))
                return out

            def close(self) -> None:
                if self.trace is not None:
                    lines = ['frame,id,name,' + ','.join(f'm{i}' for i in range(16))]
                    for fr, x, y, z in self._rows:
                        lines.append(f'{fr},1,Ball_Wood,1,0,0,0,0,1,0,0,0,0,1,0,{x},{y},{z},1')
                    self.trace.write_text('\n'.join(lines) + '\n', encoding='utf-8')

        with TemporaryDirectory() as folder:
            work = Path(folder)
            out, arrived = Refiner(
                lambda trace=None: DeadEndSim(trace=trace),
                ['steer 300 2 40,0;60,0'], work, log=lambda *_: None, beam=1,
            ).run()
            self.assertIsNotNone(arrived)
            self.assertLess(arrived, 140)
            self.assertTrue(any(c == f'step 8 {RIGHT}' for c in out))

    def test_refiner_seam_score_does_not_penalize_fast_probe_passing_exit(self):
        from ballance.autoplay.refine import Refiner
        from ballance.runtime.control import Probe

        refiner = Refiner(lambda **_: None, [], Path('.'), log=lambda *_: None)
        refiner.road = [(float(i * 2), 2.0, 0.0) for i in range(40)]
        target_at = (40.0, 2.0, 0.0)
        target_vel = (0.3, 0.0, 0.0)
        fast_past = Probe(1, 200, 0, 0, False, (56.0, 2.0, 0.0), 0.5, (0.5, 0.0, 0.0))
        slow_at = Probe(0, 200, 0, 0, False, (40.0, 2.0, 0.0), 0.3, (0.3, 0.0, 0.0))
        s_fast = refiner._score_probe(fast_past, 16.0, 20.0, target_at, target_vel, False, False)
        s_slow = refiner._score_probe(slow_at, 16.0, 20.0, target_at, target_vel, False, False)
        self.assertGreater(s_fast, s_slow)

    def test_refiner_beam_search_discovers_multistep_corner_setup(self):
        from ballance.autoplay.refine import Refiner
        from ballance.runtime.control import LEFT, Probe, UP

        class SetupSim:
            def __init__(self, frame=0, x=0.0, setup=False, deaths=0, finished=False,
                         trace: Path | None = None):
                self.state = State(frame, deaths, 0, finished, 'Wood', (x, 2.0, 0.0), (0.3, 0.0, 0.0), {}, None)
                self.setup = setup
                self.trace = trace
                self._queue: list[State] = []
                self._rows: list[tuple[int, float, float, float]] = [(frame, x, 2.0, 0.0)]

            def fork(self):
                return SetupSim(
                    self.state.frame, self.state.at[0], self.setup,
                    self.state.deaths, self.state.finished,
                )

            def _apply(self, cmd: str) -> State:
                f, (x, y, z) = self.state.frame, self.state.at
                d, fin = self.state.deaths, self.state.finished
                if cmd == 'steer 200 2 30,0;50,0':
                    for s in range(1, 101):
                        self._rows.append((f + s, x + 0.3 * s, y, 0.0))
                    f, x, fin = f + 100, 30.0, True
                elif cmd.startswith('step '):
                    _, cnt, mask = cmd.split()
                    cnt, mask = int(cnt), int(mask)
                    if mask == LEFT and not self.setup:
                        self.setup = True
                        x += 4.0
                    elif mask == UP and self.setup:
                        x += 18.0
                    elif mask == UP:
                        x += 6.0
                    else:
                        x += 1.0
                    f += cnt
                    if x >= 30.0:
                        fin = True
                self.state = State(f, d, 0, fin, 'Wood', (x, y, z), (0.4, 0.0, 0.0), {}, None)
                return self.state

            def run(self, cmd: str) -> State:
                return self._apply(cmd)

            def send(self, cmd: str) -> None:
                self._queue.append(self._apply(cmd))

            def send_step(self, frames: int, keys: int = 0) -> None:
                self.send(f'step {frames} {keys}')

            def receive(self) -> State:
                return self._queue.pop(0)

            def probe(self, hold: int, after: int, keys: tuple[int, ...], points: str):
                x, y, z = self.state.at
                out = []
                for k in keys:
                    if self.setup and k == UP:
                        # After the LEFT setup, UP dives straight to the finish!
                        nx = x + 26.0
                        out.append(Probe(k, self.state.frame + hold + 8, 0, 0, nx >= 30.0, (nx, y, z), 0.6))
                    elif not self.setup and k == UP:
                        # Looks greedily best at step 0, but stays slow.
                        out.append(Probe(k, self.state.frame + hold + 12, 0, 0, False, (x + 12.0, y, z), 0.3))
                    elif not self.setup and k == LEFT:
                        # Slightly behind UP at step 0, but stays on centerline for beam slot 2!
                        out.append(Probe(k, self.state.frame + hold + 12, 0, 0, False, (x + 10.0, y, 0.0), 0.3))
                    else:
                        out.append(Probe(k, self.state.frame + hold + 12, 0, 0, False, (x + 2.0, y, 2.0), 0.1))
                return out

            def close(self) -> None:
                if self.trace is not None:
                    lines = ['frame,id,name,' + ','.join(f'm{i}' for i in range(16))]
                    for fr, x, y, z in self._rows:
                        lines.append(f'{fr},1,Ball_Wood,1,0,0,0,0,1,0,0,0,0,1,0,{x},{y},{z},1')
                    self.trace.write_text('\n'.join(lines) + '\n', encoding='utf-8')

        with TemporaryDirectory() as folder:
            work = Path(folder)
            out, arrived = Refiner(
                lambda trace=None: SetupSim(trace=trace),
                ['steer 200 2 30,0;50,0'], work, log=lambda *_: None, beam=2,
            ).run()
            self.assertIsNotNone(arrived)
            self.assertLessEqual(arrived, 24)
            self.assertEqual(out[0], f'step 8 {LEFT}')

    def test_clear_tight_allows_apex_cutting_and_race_relaxes_doubt_without_idle(self):
        from ballance.autoplay.guide import DOUBT

        # L-shaped corner: x in [0, 8), z in [0, 4) joined with x in [4, 8), z in [0, 8)
        terrain = ground((0, 8, 0, 4, 0.0), (4, 8, 4, 8, 0.0))
        guide = Guide(terrain, (6.5, 0.0, 6.5))
        root_state = State(0, 0, 0, False, 'Wood', (1.5, 2.0, 2.5), (0.0, 0.0, 0.0), {}, None)

        class DummySim:
            def __init__(self, st):
                self.state = st
                self.stdout = None
                self.sent = []

            def fork(self):
                return DummySim(self.state)

            def step(self, frames, keys):
                return self.state

            def send(self, cmd):
                self.sent.append(cmd)
                # Return an airborne state (y=12, vy=-0.1) to test zero-idle during racing.
                self.state = State(
                    self.state.frame + 10, 0, 1, False, 'Wood',
                    (6.5, 12.0, 6.5), (0.2, -0.1, 0.2), {}, None,
                )

            def receive(self):
                return self.state

            def close(self):
                pass

        seeker = Seeker(guide, DummySim(root_state), log=lambda *_: None, restless=set(), oscillators={})
        # Diagonal grazing the inside corner cells (3, 3) and (4, 4): rejected by safe clear(),
        # allowed by tight=True.
        a, b = (1.5, 0.0, 1.5), (6.5, 0.0, 6.5)
        self.assertFalse(seeker.clear(a, b, tight=False))
        self.assertTrue(seeker.clear(a, b, tight=True))
        # Cutting straight across the empty quadrant (1.5, 6.5) is still rejected even with tight=True.
        self.assertFalse(seeker.clear((1.5, 0.0, 3.5), (1.5, 0.0, 6.5), tight=True))

        # Racing temporarily relaxes flight_doubt to 0 and skips airborne idle settle.
        observed_doubt = []
        orig_seek = seeker.seek

        def spy_seek(tries):
            observed_doubt.append(seeker.base.flight_doubt)
            return orig_seek(tries)

        seeker.seek = spy_seek
        seeker.options = lambda node: [('rush 16', ('steer 60 0 6.5,6.5,,rush',), 0.0, '', ())]
        initial_goal = seeker._node(
            seeker.root, 'init', ('steer 100 0 6.5,6.5',),
            State(100, 0, 1, False, 'Wood', (6.5, 2.0, 6.5), (0.0, 0.0, 0.0), {}, None),
            DummySim(root_state),
        )
        initial_goal.done = True
        raced = seeker.race(initial_goal, tries=5)
        self.assertEqual(observed_doubt, [0.0])
        self.assertEqual(seeker.base.flight_doubt, DOUBT)
        self.assertEqual(raced.state.frame, 10)
        self.assertEqual(raced.commands, ('steer 60 0 6.5,6.5,,rush',))

    def test_learn_sees_is_invariant_under_camera_yaw_rotation(self):
        from ballance.autoplay.learn import Course

        # World A: corridor along +X (x in [0, 30), z in [0, 6)), camera facing +X (fx=1, fz=0, rx=0, rz=-1)
        terrain_a = ground((0, 30, 0, 6, 0.0), (10, 14, 0, 2, 1.5))
        guide_a = Guide(terrain_a, (28.5, 0.0, 2.5))
        state_a = State(
            0, 0, 0, False, 'Wood', (8.5, 2.0, 2.5), (0.35, 0.05, -0.10),
            {1: ('Crate', (14.5, 2.0, 0.5))}, None,
            camera=(1.0, 0.0, 0.0, -1.0),
        )

        # World B: exact 90-deg CCW rotation around Y: (x, z) -> (-z, x),
        # so +X maps to +Z and -Z maps to +X; camera faces +Z (fx=0, fz=1, rx=1, rz=0).
        layers_b: dict[tuple[int, int], list[float]] = {}
        for (i, j), hs in terrain_a.layers.items():
            # Cell centre (i + 0.5, j + 0.5) rotates to (-j - 0.5, i + 0.5) -> cell (-j - 1, i)
            layers_b[(-j - 1, i)] = list(hs)
        terrain_b = Terrain(layers_b, set(), {}, {}, {})
        guide_b = Guide(terrain_b, (-2.5, 0.0, 28.5))
        state_b = State(
            0, 0, 0, False, 'Wood', (-2.5, 2.0, 8.5), (0.10, 0.05, 0.35),
            {1: ('Crate', (-0.5, 2.0, 14.5))}, None,
            camera=(0.0, 1.0, 1.0, 0.0),
        )

        class StaticSim:
            def __init__(self, st):
                self.state = st

            def fork(self):
                return StaticSim(self.state)

            def run(self, cmd):
                return self.state

            def close(self):
                pass

        course_a = Course(lambda: StaticSim(state_a), [], terrain_a, [guide_a])
        course_b = Course(lambda: StaticSim(state_b), [], terrain_b, [guide_b])
        try:
            obs_a = course_a.sees(state_a)
            obs_b = course_b.sees(state_b)
            np.testing.assert_allclose(obs_a, obs_b, atol=1e-5)
        finally:
            course_a.close()
            course_b.close()

    def test_games_failure_weighted_starts_prioritize_hard_starts(self):
        from ballance.autoplay.learn import Course, Games, START_UNIFORM

        terrain = ground((0, 30, 0, 4, 0.0))
        guide = Guide(terrain, (28.5, 0.0, 1.5))

        class StartSim:
            def __init__(self, frame):
                self.state = State(frame, 0, 0, False, 'Wood', (1.5, 2.0, 1.5), (0.0, 0.0, 0.0), {}, None)

            def fork(self):
                return StartSim(self.state.frame)

            def run(self, cmd):
                self.state = State(self.state.frame + 160, 0, 0, False, 'Wood', (5.5, 2.0, 1.5), (0.0, 0.0, 0.0), {}, None)
                return self.state

            def close(self):
                pass

        course = Course(lambda: StartSim(0), ['step 160 1', 'step 160 1'], terrain, [guide])
        self.assertEqual(len(course.starts), 3)
        games = Games(course, count=3, seed=7)
        try:
            games.start_tries[:] = [10.0, 10.0, 10.0]
            games.start_fails[:] = [0.0, 0.0, 9.0]
            weights = games.start_weights()
            self.assertAlmostEqual(float(weights.sum()), 1.0, places=6)
            self.assertGreater(weights[2], 2.0 * weights[0])
            self.assertGreaterEqual(weights[0], START_UNIFORM / 3.0)
        finally:
            games.close()
            course.close()

    def test_collect_demonstrations_and_zero_rollback_evaluation(self):
        from ballance.autoplay.learn import (
            KEY_TO_INDEX, Course, collect_demonstrations, evaluate_policy, normalize_key_mask,
        )
        from ballance.runtime.control import DOWN, LEFT, RIGHT, UP

        self.assertEqual(normalize_key_mask(UP | DOWN | RIGHT), RIGHT)
        self.assertEqual(normalize_key_mask(LEFT | RIGHT | UP), UP)

        terrain = ground((0, 20, 0, 4, 0.0))
        guide = Guide(terrain, (18.5, 0.0, 1.5))

        class LineSim:
            def __init__(self, frame=0, x=1.5, deaths=0, finished=False):
                self.state = State(
                    frame, deaths, 0, finished, 'Wood', (x, 2.0, 1.5), (0.0, 0.0, 0.0), {}, None,
                    camera=(1.0, 0.0, 0.0, -1.0),
                )

            def fork(self):
                return LineSim(self.state.frame, self.state.at[0], self.state.deaths, self.state.finished)

            def step(self, frames: int, keys: int) -> State:
                f = self.state.frame + frames
                x, d, fin = self.state.at[0], self.state.deaths, self.state.finished
                if keys == UP:
                    x += 0.5 * frames
                    if x >= 18.0:
                        fin = True
                elif keys == DOWN:
                    d += 1
                self.state = State(f, d, 0, fin, 'Wood', (x, 2.0, 1.5), (0.5, 0.0, 0.0), {}, None,
                                   camera=(1.0, 0.0, 0.0, -1.0), keys=keys)
                return self.state

            def run(self, cmd: str) -> State:
                _, frames, mask = cmd.split()
                return self.step(int(frames), int(mask))

            def close(self):
                pass

        cmds = [f'step 12 {UP}', f'step 24 {UP}']
        course = Course(lambda: LineSim(), cmds, terrain, [guide])
        try:
            obs, act = collect_demonstrations(course, lambda: LineSim(), cmds)
            self.assertEqual(obs.shape[0], 9)
            self.assertTrue(np.all(act == KEY_TO_INDEX[UP]))

            good = evaluate_policy(course, lambda _: KEY_TO_INDEX[UP], limit=200, episodes=2)
            self.assertEqual(good.successes, 2)
            self.assertEqual(good.success_rate, 1.0)
            self.assertIsNotNone(good.best_frame)

            bad = evaluate_policy(course, lambda _: KEY_TO_INDEX[DOWN], limit=200, episodes=2)
            self.assertEqual(bad.successes, 0)
            self.assertEqual(bad.success_rate, 0.0)
            self.assertIsNone(bad.best_frame)
        finally:
            course.close()

    def test_solver_direct_route_possible_distinguishes_clear_and_blocked(self):
        from ballance.autoplay.guide import NOWHERE
        from ballance.autoplay.solve import Solver

        class FakeWays:
            def __init__(self, kinds):
                self.kinds = kinds

        class FakeGuide:
            def __init__(self, ways, steps, rem):
                self.ways = ways
                self._steps = steps
                self._rem = rem

            def start_from(self, at, ball):
                pass

            def steps(self, at, ball, limit):
                return self._steps

            def remaining(self, at, ball):
                return self._rem

        class FakeSolver:
            def __init__(self, guide):
                self._guide = guide

            def guide(self, sector, there, retry=False):
                return self._guide

        st = State(0, 0, 0, False, 'Wood', (0.0, 2.0, 0.0), (0.0, 0.0, 0.0), {}, None)
        clear_ways = FakeWays([('floor',), ('flight', 0.8, 5), ('grade', 0.2, ('floor',))])
        clear_solver = FakeSolver(FakeGuide(clear_ways, [(0, 1, 1.0, 0), (1, 2, 2.0, 1), (2, 3, 1.0, 2)], 20.0))
        self.assertTrue(Solver._direct_route_possible(clear_solver, 2, st, st))

        for blocker in (('unknown',), ('push',), ('ride',), ('grade', 0.3, ('blocked launch',))):
            blocked_ways = FakeWays([('floor',), blocker])
            blocked_solver = FakeSolver(FakeGuide(blocked_ways, [(0, 1, 1.0, 0), (1, 2, 2.0, 1)], 20.0))
            self.assertFalse(Solver._direct_route_possible(blocked_solver, 1, st, st))

        unreachable_solver = FakeSolver(FakeGuide(clear_ways, [(0, 1, 1.0, 0)], NOWHERE))
        self.assertFalse(Solver._direct_route_possible(unreachable_solver, 2, st, st))

    def test_refiner_drive_beats_baseline_continuously_and_falls_back_when_slower(self):
        from ballance.autoplay.refine import Refiner
        from ballance.runtime.control import Probe, UP

        class DriveSim:
            def rebase(self):
                pass

            def __init__(self, frame=0, x=0.0, deaths=0, finished=False, slow_drive=False,
                         trace: Path | None = None):
                self.state = State(frame, deaths, 0, finished, 'Wood', (x, 2.0, 0.0), (0.3, 0.0, 0.0), {}, None)
                self.slow_drive = slow_drive
                self.trace = trace
                self._queue: list[State] = []
                self._rows: list[tuple[int, float, float, float]] = [(frame, x, 2.0, 0.0)]

            def fork(self):
                return DriveSim(
                    self.state.frame, self.state.at[0], self.state.deaths,
                    self.state.finished, self.slow_drive,
                )

            def _apply(self, cmd: str) -> State:
                f, (x, y, z) = self.state.frame, self.state.at
                d, fin = self.state.deaths, self.state.finished
                if cmd == 'steer 200 2 20,0;40,0':
                    for s in range(1, 101):
                        self._rows.append((f + s, x + 0.2 * s, y, 0.0))
                    f, x = f + 100, 20.0
                elif cmd == 'steer 200 0 40,0':
                    if x < 18.0:
                        f, d = f + 10, d + 1
                    else:
                        for s in range(1, 101):
                            self._rows.append((f + s, x + 0.2 * s, y, 0.0))
                        f, x, fin = f + 100, 40.0, True
                elif cmd.startswith('step '):
                    _, cnt, mask = cmd.split()
                    cnt, mask = int(cnt), int(mask)
                    speed = 0.1 if self.slow_drive else (0.8 if mask == UP else 0.15)
                    x += speed * cnt
                    f += cnt
                    if x >= 40.0:
                        fin = True
                self.state = State(f, d, 0, fin, 'Wood', (x, y, z), (0.5, 0.0, 0.0), {}, None)
                return self.state

            def run(self, cmd: str) -> State:
                return self._apply(cmd)

            def send(self, cmd: str) -> None:
                self._queue.append(self._apply(cmd))

            def send_step(self, frames: int, keys: int = 0) -> None:
                self.send(f'step {frames} {keys}')

            def receive(self) -> State:
                return self._queue.pop(0)

            def probe(self, hold: int, after: int, keys: tuple[int, ...], points: str):
                x, y, z = self.state.at
                out = []
                for k in keys:
                    if self.slow_drive:
                        dx = 0.8
                    else:
                        dx = 12.0 if k == UP else 2.0
                    nx = x + dx
                    out.append(Probe(k, self.state.frame + hold + 8, 0, 0, nx >= 40.0, (nx, y, z), 0.8 if k == UP else 0.15))
                return out

            def close(self) -> None:
                if self.trace is not None:
                    lines = ['frame,id,name,' + ','.join(f'm{i}' for i in range(16))]
                    for fr, x, y, z in self._rows:
                        lines.append(f'{fr},1,Ball_Wood,1,0,0,0,0,1,0,0,0,0,1,0,{x},{y},{z},1')
                    self.trace.write_text('\n'.join(lines) + '\n', encoding='utf-8')

        with TemporaryDirectory() as folder:
            work = Path(folder)
            cmds = ['steer 200 2 20,0;40,0', 'steer 200 0 40,0']
            # Fast continuous beam drive completes well below baseline 200 frames with pure step commands.
            out, arrived = Refiner(
                lambda trace=None: DriveSim(trace=trace), cmds, work, log=lambda *_: None, beam=2,
            ).run()
            self.assertIsNotNone(arrived)
            self.assertLess(arrived, 100)
            self.assertTrue(all(c.startswith('step 8 ') for c in out))

            # When continuous drive cannot beat best, it returns None cleanly and leaves baseline intact.
            slow_refiner = Refiner(
                lambda trace=None: DriveSim(slow_drive=True, trace=trace), cmds, work, log=lambda *_: None, beam=2,
            )
            out_slow, arrived_slow = slow_refiner.run()
            self.assertIsNone(slow_refiner.drive(200))
            self.assertEqual(arrived_slow, 200)
            self.assertEqual(out_slow, cmds)

    def test_refiner_drive_sectors_chains_best_beam_per_sector(self):
        from ballance.autoplay.refine import Refiner
        from ballance.runtime.control import Probe, UP

        class TwoSectorSim:
            def rebase(self):
                pass

            def __init__(self, frame=0, x=0.0, cp=0, deaths=0, finished=False, trace: Path | None = None):
                self.state = State(frame, deaths, cp, finished, 'Wood', (x, 2.0, 0.0), (0.3, 0.0, 0.0), {}, None)
                self.trace = trace
                self._queue: list[State] = []
                self._rows: list[tuple[int, float, float, float]] = [(frame, x, 2.0, 0.0)]

            def fork(self):
                return TwoSectorSim(
                    self.state.frame, self.state.at[0], self.state.checkpoints,
                    self.state.deaths, self.state.finished,
                )

            def _apply(self, cmd: str) -> State:
                f, (x, y, z) = self.state.frame, self.state.at
                cp, d, fin = self.state.checkpoints, self.state.deaths, self.state.finished
                if cmd == 'steer 200 1 20,0;40,0':
                    for s in range(1, 101):
                        self._rows.append((f + s, x + 0.2 * s, y, 0.0))
                    f, x, cp = f + 100, 20.0, 1
                elif cmd == 'steer 200 0 40,0':
                    for s in range(1, 101):
                        self._rows.append((f + s, x + 0.2 * s, y, 0.0))
                    f, x, fin = f + 100, 40.0, True
                elif cmd.startswith('step '):
                    _, cnt, mask = cmd.split()
                    cnt, mask = int(cnt), int(mask)
                    # hold=6 is fastest on sector 1 (cp=0); hold=8 is fastest on sector 2 (cp=1).
                    if mask == UP:
                        speed = 1.0 if (cp == 0 and cnt == 6) or (cp == 1 and cnt == 8) else 0.5
                    else:
                        speed = 0.1
                    x += speed * cnt
                    f += cnt
                    if x >= 20.0 and cp == 0:
                        cp = 1
                    if x >= 40.0:
                        fin = True
                self.state = State(f, d, cp, fin, 'Wood', (x, y, z), (0.5, 0.0, 0.0), {}, None)
                return self.state

            def run(self, cmd: str) -> State:
                return self._apply(cmd)

            def send(self, cmd: str) -> None:
                self._queue.append(self._apply(cmd))

            def send_step(self, frames: int, keys: int = 0) -> None:
                self.send(f'step {frames} {keys}')

            def receive(self) -> State:
                return self._queue.pop(0)

            def probe(self, hold: int, after: int, keys: tuple[int, ...], points: str):
                x, y, z = self.state.at
                cp = self.state.checkpoints
                return [
                    Probe(
                        k, self.state.frame + hold + 8, 0,
                        1 if (cp == 0 and x + (10.0 if k == UP else 1.0) >= 20.0) else cp,
                        x + (10.0 if k == UP else 1.0) >= 40.0,
                        (x + (10.0 if k == UP else 1.0), y, z),
                        0.8 if k == UP else 0.1,
                    )
                    for k in keys
                ]

            def close(self) -> None:
                if self.trace is not None:
                    lines = ['frame,id,name,' + ','.join(f'm{i}' for i in range(16))]
                    for fr, x, y, z in self._rows:
                        lines.append(f'{fr},1,Ball_Wood,1,0,0,0,0,1,0,0,0,0,1,0,{x},{y},{z},1')
                    self.trace.write_text('\n'.join(lines) + '\n', encoding='utf-8')

        with TemporaryDirectory() as folder:
            work = Path(folder)
            cmds = ['steer 200 1 20,0;40,0', 'steer 200 0 40,0']
            out, arrived = Refiner(
                lambda trace=None: TwoSectorSim(trace=trace), cmds, work, log=lambda *_: None, beam=2,
            ).run()
            self.assertIsNotNone(arrived)
            # Optimal mix: 4*6=24 frames on sector 1 + 3*8=24 frames on sector 2 = 48 frames (vs 200).
            self.assertLessEqual(arrived, 56)
            self.assertTrue(any(c.startswith('step 6 ') for c in out))
            self.assertTrue(any(c.startswith('step 8 ') for c in out))

    def test_per_ball_flight_margin_blocks_unrealistic_paper_and_wood_jumps(self):
        self.assertTrue(_flight_allowed('Paper', ('flight', 0.65, 1)))
        self.assertFalse(_flight_allowed('Paper', ('flight', 0.70, 5)))
        self.assertTrue(_flight_allowed('Stone', ('flight', 0.65, 1)))
        self.assertFalse(_flight_allowed('Stone', ('flight', 0.70, 2)))
        self.assertTrue(_flight_allowed('Wood', ('flight', 0.90, 1)))
        self.assertFalse(_flight_allowed('Wood', ('flight', 0.95, 2)))

    def test_short_slot_pusher_adapts_run_back_and_emits_compact_push(self):
        # Floor behind pusher ends at x = 140, so default run_back = 14.0 (x = 142.4) is off-cliff.
        short_ways = Ways(ground((120, 140, -4, 4, 0.0)))
        slide = SlidePusher(Pusher('P_Modul_01_01', (-1.0, 0.0)), 1, (128.4, 1.1, 0.0))
        fitted = Solver._fit_pusher(slide, short_ways)
        self.assertLess(fitted.run_back, 14.0)
        self.assertEqual(fitted.run_back, 10.5)
        self.assertLess(fitted.approach[0], 141.0)

        state = SimpleNamespace(ball='Stone', at=(138.0, 2.0, 0.0))
        acts = fitted.actions(state)
        self.assertEqual(len(acts), 2)
        starts = [parse(cmds[0].split()[-1])[0].x for _, cmds in acts]
        self.assertAlmostEqual(starts[0], 139.0, places=1)
        self.assertAlmostEqual(starts[1], 136.5, places=1)

        # Full floor keeps default run_back = 14.0 and includes a compact 9.5 fallback.
        long_ways = Ways(ground((120, 150, -4, 4, 0.0)))
        long_fitted = Solver._fit_pusher(slide, long_ways)
        self.assertEqual(long_fitted.run_back, 14.0)
        self.assertEqual(len(long_fitted.actions(state)), 2)

    def test_reach_floor_run_up_requires_controlled_speed_and_stages_ball(self):
        target = ReachFloor('stacked crates', (10.0, 0.0, 0.0), 'Stone', run_up=True)
        fast = State(10, 0, 0, False, 'Stone', (10.0, 2.0, 0.0), (0.0, 0.0, 0.24), {}, None)
        slow = State(20, 0, 0, False, 'Stone', (10.0, 2.0, 0.0), (0.0, 0.0, 0.10), {}, None)
        self.assertFalse(target.reached(fast))
        self.assertTrue(target.reached(slow))
        acts = target.actions(fast)
        self.assertEqual(len(acts), 1)
        self.assertEqual(acts[0][0], 'stage for run-up')
        self.assertIn('10,0', acts[0][1][0])

        normal = ReachFloor('P_Modul_01_01', (10.0, 0.0, 0.0), 'Stone', run_up=False)
        self.assertTrue(normal.reached(fast))
        self.assertEqual(normal.actions(fast), [])

    def test_mechanism_ordering_puts_blocker_first_and_keeps_cleared_state(self):
        from collections import deque

        # U-shaped corridor: start at (2.5, 0, 2.5), pusher blocks x in [24..28),
        # switch lies on the return leg closer in Euclidean distance to start than pusher's approach!
        terrain = ground((0, 36, 0, 4, 0.0), (32, 36, 4, 16, 0.0), (10, 36, 12, 16, 0.0))
        in_way = {(i, j, 0): 'P_Modul_01_01:P_Modul_01_Pusher' for i in range(24, 28) for j in range(4)}
        ways = Ways(terrain, in_way=in_way)
        solver = Solver.__new__(Solver)
        solver.ways = lambda state: ways

        start = State(0, 0, 0, False, 'Stone', (2.5, 2.0, 2.5), (0.0, 0.0, 0.0), {}, None)
        pusher = SlidePusher(Pusher('P_Modul_01_01:P_Modul_01_Pusher', (-1.0, 0.0)), 1, (26.0, 1.1, 2.0), run_back=8.0)
        switch = PressSwitch(BridgeSwitch('P_Modul_37_01:P_Modul_37_Switch', (14.5, 0.0, 14.0), (-1.0, 0.0)), 2)
        # Naive Euclidean sorting puts switch before pusher even though pusher blocks switch.
        self.assertLess(math.dist(switch.approach, start.at), math.dist(pusher.approach, start.at))
        ordered = solver._order_mechanisms(start, start, [switch, pusher])
        self.assertEqual(ordered, [pusher, switch])

        # _try_mechanisms defers a failed mechanism, clears the next one, and keeps the cleared state.
        class DummySim:
            def __init__(self, frame=0, tag='root'):
                self.state = State(frame, 0, 0, False, 'Stone', (2.5, 2.0, 2.5), (0.0, 0.0, 0.0), {}, None)
                self.tag = tag
                self.closed = False

            def fork(self):
                return DummySim(self.state.frame, tag=f'{self.tag}+')

            def close(self):
                self.closed = True

        events = []
        solver.log = lambda *_: None
        solver.goals = ['PC_TwoFlames_01']
        solver.ground = SimpleNamespace(marks={'PC_TwoFlames_01': (12.0, 0.0, 14.0)})
        solver.bridge_switches = {}
        solver.pushers = {}

        class FakeSeeker:
            def __init__(self, entry, objective):
                self.entry = entry
                self.objective = objective
                self.tries = 5
                self.closed = False
                self.nodes = {'root': SimpleNamespace(left=10.0, state=entry.state, label='start', rounds=0, came={})}
                self.guide = SimpleNamespace(ways=ways, steps=lambda *_: [])

            def seek(self, cap):
                name = 'final' if self.objective is None else (
                    self.objective.part if isinstance(self.objective, ReachFloor)
                    else self.objective.switch.part if isinstance(self.objective, PressSwitch)
                    else self.objective.pusher.part
                )
                events.append((name, self.entry.tag))
                if self.objective is switch:
                    return None
                if self.objective is pusher:
                    nxt = DummySim(50, tag='cleared_pusher')
                    return SimpleNamespace(
                        parent=None, label='slide pusher', commands=('steer 10 0 1,1',),
                        state=nxt.state, sim=nxt,
                    )
                if isinstance(self.objective, ReachFloor):
                    return None
                # Final sector search must receive the cleared_pusher state, not root!
                nxt = DummySim(90, tag='won')
                return SimpleNamespace(
                    parent=None, label='go', commands=('steer 10 0 2,2',),
                    state=nxt.state, sim=nxt,
                )

            def close(self, keep=None):
                self.closed = True

        solver._mechanism_search = lambda obj, there, st: SimpleNamespace(
            part=obj.part if isinstance(obj, ReachFloor)
            else obj.switch.part if isinstance(obj, PressSwitch) else obj.pusher.part,
            kind='return' if isinstance(obj, ReachFloor) else 'mech',
            ways=ways, actions=[obj], limit=100, flight_doubt=0.0,
        )
        solver._seeker = lambda sec, there, entry, n, *, guide=None, objective=None: FakeSeeker(entry, objective)
        solver._report_failure = lambda seeker: None

        root_sim = DummySim(0, tag='root')
        attempt = solver._try_mechanisms(
            1, root_sim.state, root_sim, tries=400, at_checkpoint=False,
            prepared=(deque([switch, pusher]), [], []),
        )
        self.assertIsNotNone(attempt)
        self.assertEqual(events[0], ('P_Modul_37_01:P_Modul_37_Switch', 'root'))
        self.assertEqual(events[1], ('P_Modul_01_01:P_Modul_01_Pusher', 'root'))
        # Switch retried after pusher progressed, then final sector search ran from cleared state!
        self.assertEqual(events[-1][0], 'final')
        self.assertTrue(events[-1][1].startswith('cleared_pusher'))

    def test_solid_spans_block_flights_and_falls_through_walls_while_allowing_underpasses(self):
        from ballance.autoplay.search import neighbours

        # Upper ledge (i=0..9, y=0) meets a wall/arch at i=10 spanning [-3.5, +4.0]
        # over a lower track (i=10..20, y=-4.0).
        terr = ground((0, 10, 0, 4, 0.0), (10, 20, 0, 4, -4.0))
        for j in range(4):
            terr.spans[(10, j)] = [(-8.0, -4.0), (-3.5, 4.0)]
        self.assertFalse(any(
            step[0] == 10 and step[2] == 0
            for step, _ in neighbours(terr, (9, 1, 0))
        ))
        ways = Ways(terr)
        # No flight from the upper ledge may clip through the solid wall at i=10 to the lower track.
        self.assertFalse(any(
            src == (9, 1, 0) and dst[0] >= 10
            for src, dst in ways.flights
        ))

        # By contrast, an elevated overpass (span [+6.0, +8.0]) allows flying cleanly underneath.
        underpass = ground((0, 10, 0, 4, 0.0), (14, 22, 0, 4, 0.0))
        for i in range(10, 14):
            for j in range(4):
                underpass.spans[(i, j)] = [(6.0, 8.0)]
        u_ways = Ways(underpass)
        self.assertTrue(any(
            src == (9, 1, 0) and dst[0] >= 14
            for src, dst in u_ways.flights
        ))

    def test_drop_bridge_detects_orientation_material_and_push_actions(self):
        from ballance.core.obj import Triangle
        from ballance.extract.scene import SceneObject

        bridge = DropBridge('P_Modul_25_02:P_Modul_25_Bridge', 7, (20.0, 0.0, 2.0), (1.0, 0.0), 'Stone')
        self.assertAlmostEqual(bridge.approach[0], 14.5)
        self.assertAlmostEqual(bridge.approach[2], 2.0)

        upright = (0.0, -1.0, 0.0, -1.0, 0.0, 0.0, 0.0, 0.0, -1.0)
        fallen = (1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0)
        self.assertFalse(bridge.opened(upright))
        self.assertTrue(bridge.opened(fallen))
        self.assertFalse(bridge.reached(SimpleNamespace(turns={7: upright})))
        self.assertTrue(bridge.reached(SimpleNamespace(turns={7: fallen})))

        near_stone = SimpleNamespace(ball='Stone', at=(15.0, 2.0, 2.0))
        near_wood = SimpleNamespace(ball='Wood', at=(15.0, 2.0, 2.0))
        near_paper = SimpleNamespace(ball='Paper', at=(15.0, 2.0, 2.0))
        self.assertEqual(len(bridge.actions(near_stone)), 3)
        self.assertEqual(len(bridge.actions(near_wood)), 3)
        self.assertEqual(bridge.actions(near_paper), [])

        # Solver._drop_bridges detects standing bridge, infers fall axis (-axes[3], -axes[5]),
        # and picks Wood when no Stone trafo is reachable.
        ways = Ways(ground((0, 20, 0, 5, 0.0)))
        tri = Triangle('', [(19.8, 0.0, 0.0), (20.2, 9.6, 4.0), (19.8, 9.6, 0.0)], [], [])
        part = SceneObject('P_Modul_25_01:P_Modul_25_Bridge', [], [tri], (20.0, 0.0, 2.0))
        state = State(
            0, 0, 0, False, 'Wood', (2.5, 2.0, 2.0), (0.0, 0.0, 0.0),
            {7: ('B', (20.0, 0.0, 2.0))}, None, turns={7: upright},
        )
        solver = Solver.__new__(Solver)
        found = solver._drop_bridges(state, state, {7: part}, ways)
        self.assertEqual(len(found), 1)
        self.assertEqual(found[0].towards, (1.0, 0.0))
        self.assertEqual(found[0].material, 'Wood')

    def test_holding_uses_solid_spans_for_tall_funnel_walls_and_drops_tall_wall_flanks(self):
        layers, faces, spans = {}, {}, {}
        for j in range(10):
            # Funnel floor at x=5 cradled between two +8.0 tall solid walls at x=4 and x=6.
            layers[(5, j)], faces[(5, j)] = [0.0], [-1.0]
            spans[(4, j)] = [(-4.0, 8.0)]
            spans[(6, j)] = [(-4.0, 8.0)]
            # Outer flank at x=7 beside tall wall x=6 facing abyss at x=8 must be dropped.
            layers[(7, j)], faces[(7, j)] = [0.0], [-1.0]
            # Real single-tube rail at x=14 beside low companion lip (+1.4) at x=15 stays kept.
            layers[(14, j)], faces[(14, j)] = [0.0], [-1.0]
            layers[(15, j)], faces[(15, j)] = [1.4], [-1.0]
            spans[(15, j)] = [(-2.0, 1.4)]
            # Lower rail trough at x=21 beside overhanging upper tube (u=1.5, t=3.1) at x=20
            # and companion lip (+0.4) at x=22 stays cradled (not shadowed by spans).
            layers[(20, j)], faces[(20, j)] = [3.1], [-1.0]
            spans[(20, j)] = [(1.5, 3.1)]
            layers[(21, j)], faces[(21, j)] = [0.0], [-1.0]
            layers[(22, j)], faces[(22, j)] = [0.4], [-1.0]
        beams = set()
        kept = _holding(layers, faces, beams, spans)
        self.assertIn((5, 5), kept)
        self.assertNotIn((7, 5), kept)
        self.assertIn((14, 5), kept)
        self.assertIn((14, 5, 0.0), beams)
        self.assertIn((21, 5), kept)

    def test_stack_actions_deduplicates_runout_side_and_accepts_both_exits(self):
        stack = LowerStack('stack', (3.5, 2.5, 2.5), 3, (3.5, 7.3, 2.5), (1.0, 0.0))
        bend = Ways(ground((0, 15, 0, 5, 0), (10, 14, 5, 24, 0)))
        start = State(0, 0, 0, False, 'Stone', (1.5, 2.0, 2.5), (0.0, 0.0, 0.0), {}, None)
        actions = Solver._stack_actions(stack, bend, start)
        self.assertEqual(len(actions), 2)
        combined = next(a for a in actions if a.both)
        acts = combined.actions(SimpleNamespace(ball='Stone', at=combined.approach))
        labels_seen = {label for label, _ in acts}
        self.assertIn('dislodge crate and roll through', labels_seen)
        self.assertIn('dislodge crate and back away', labels_seen)
        # Deployed stone satisfies reached() from either side when both=True.
        st_front = SimpleNamespace(at=(9.0, 2.0, 2.5), bodies={3: ('Stone', (3.5, 2.5, 2.5))})
        st_back = SimpleNamespace(at=(-5.0, 2.0, 2.5), bodies={3: ('Stone', (3.5, 2.5, 2.5))})
        self.assertTrue(combined.reached(st_front))
        self.assertTrue(combined.reached(st_back))

    def test_pusher_exit_allows_any_ball_and_cleared_continuation_keeps_budget(self):
        exit_any = ReachFloor('P_Modul_01_01', (10.0, 0.0, 0.0), None)
        paper_at = State(10, 0, 0, False, 'Paper', (10.0, 2.0, 0.0), (0.0, 0.0, 0.0), {}, None)
        wood_at = State(10, 0, 0, False, 'Wood', (10.0, 2.0, 0.0), (0.0, 0.0, 0.0), {}, None)
        self.assertTrue(exit_any.reached(paper_at))
        self.assertTrue(exit_any.reached(wood_at))

        slide = SlidePusher(Pusher('P_Modul_01_01:P_Modul_01_Pusher', (-1.0, 0.0)), 1, (20.0, 1.1, 10.0))
        self.assertIsNone(Solver._pusher_exit(slide, (20.0, 0.0, 40.0)).material)

    def test_pusher_is_pushed_by_stone_only_where_the_sector_has_stone(self):
        floor = ground((0, 60, 0, 5, 0.0))
        pusher = Pusher('P_Modul_01_01:P_Modul_01_Pusher', (1.0, 0.0))
        slide = SlidePusher(pusher, 1, (20.0, 1.1, 2.5))
        wood = State(0, 0, 0, False, 'Wood', (1.5, 2.0, 2.5), (0.0, 0.0, 0.0), {}, None)
        stone = State(0, 0, 0, False, 'Stone', (1.5, 2.0, 2.5), (0.0, 0.0, 0.0), {}, None)
        goal = (30.5, 2.0, 2.5)

        def pick(trafos, state):
            return Solver._pusher_ball(slide, Ways(floor, trafos=trafos), state, goal).material

        # Stone within the sector, or already held: the stone pushes, as before.
        self.assertEqual(pick({'P_Trafo_Stone_01': (3.5, 2.0, 2.5)}, wood), 'Stone')
        self.assertEqual(pick({}, stone), 'Stone')
        # Becoming stone means passing the sector's goal, or there is no stone: the ball one has.
        self.assertIsNone(pick({'P_Trafo_Stone_01': (45.5, 2.0, 2.5)}, wood))
        self.assertIsNone(pick({}, wood))
        any_ball = replace(slide, ball=None)
        self.assertTrue(any_ball.actions(State(0, 0, 0, False, 'Wood', any_ball.approach,
                                               (0.0, 0.0, 0.0), {}, None)))
        self.assertFalse(slide.actions(State(0, 0, 0, False, 'Wood', slide.approach,
                                             (0.0, 0.0, 0.0), {}, None)))

    def test_pushers_go_to_the_ball_at_hand_only_after_the_usual_passes_fail(self):
        def run(solved_in):
            solver = Solver.__new__(Solver)
            solver.log = lambda _: None
            solver._terrain_search = True
            solver._pushers_at_hand = False
            passes = []

            def search():
                passes.append(solver._pushers_at_hand)
                solver._pushers_at_hand_help = True  # a pusher could take the ball at hand
                return 'way' if len(passes) == solved_in else None

            found = solver._with_terrain_fallback(
                1, SimpleNamespace(rebase=lambda: None), False, search,
            )
            return found, passes, solver._pushers_at_hand

        self.assertEqual(run(1), ('way', [False], False))
        self.assertEqual(run(2), ('way', [False, False], False))
        self.assertEqual(run(3), ('way', [False, False, True], False))
        self.assertEqual(run(4), (None, [False, False, True], False))

    def test_aids_lead_and_the_usual_passes_follow_where_they_were_used(self):
        def run(solved_in, used):
            solver = Solver.__new__(Solver)
            solver.log = lambda _: None
            solver._terrain_search = True
            solver._pushers_at_hand = solver._aids = False
            passes = []

            def search():
                passes.append((solver._pushers_at_hand, solver._aids))
                solver._pushers_at_hand_help = True
                solver._aids_help = solver._aids_help or used
                return 'way' if len(passes) == solved_in else None

            found = solver._with_terrain_fallback(
                1, SimpleNamespace(rebase=lambda: None), False, search,
            )
            return found, passes, solver._pushers_at_hand, solver._aids

        aided = [(False, True), (False, True)]
        usual = [(False, False), (False, False)]
        pushers = [(True, False)]
        self.assertEqual(run(1, True), ('way', aided[:1], False, False))
        self.assertEqual(run(3, True), ('way', aided + usual[:1], False, False))
        self.assertEqual(run(6, True), (None, aided + usual + pushers, False, False))
        # With nothing for the aids, the passes are the usual ones.
        self.assertEqual(run(4, False), (None, aided + pushers, False, False))

    def test_stacks_met_before_a_mechanism_are_lowered_first_by_the_aids(self):
        ways = Ways(ground((0, 60, 0, 5, 0.0)))
        start = State(0, 0, 0, False, 'Stone', (1.5, 2.0, 2.5), (0.0, 0.0, 0.0), {}, None)
        bridge = DropBridge('P_Modul_25_01:P_Modul_25_Bridge', 7, (40.5, 0.0, 2.5), (1.0, 0.0))
        before = LowerStack('P_Modul_34_01', (15.5, 2.5, 2.5), 3, (15.5, 4.0, 2.5), (1.0, 0.0))
        beyond = LowerStack('P_Modul_34_02', (55.5, 2.5, 2.5), 4, (55.5, 4.0, 2.5), (1.0, 0.0))
        self.assertEqual(
            Solver._stacks_before_mechanisms(ways, start, [bridge], [before, beyond]), [before],
        )
        self.assertEqual(Solver._stacks_before_mechanisms(ways, start, [], [before]), [])

    def test_drawbridge_tipped_by_an_arm_is_dropped_by_turning_the_arm(self):
        from ballance.core.obj import Triangle
        from ballance.extract.scene import SceneObject

        # The plank falls towards -z; the arm reaches from it to a paddle 20 to the left.
        hinge = (20.0, 0.0, 30.0)
        arm = SceneObject('P_Modul_17_01:Modul17_Dreharme', [], [Triangle(
            '', [(21.0, 1.5, 30.0), (0.0, 1.5, 30.5), (0.0, 1.5, 29.5)], [], [],
        )], (10.0, 4.0, 30.0))
        ways = Ways(ground((-5, 25, 15, 45, 0.0)))
        paddle = Solver._arm_paddle(hinge, ways, {9: arm})
        self.assertIsNotNone(paddle)
        self.assertAlmostEqual(paddle[0], 0.0)
        self.assertAlmostEqual(paddle[2], 30.5)
        self.assertIsNone(Solver._arm_paddle((20.0, 0.0, 10.0), ways, {9: arm}))

        bridge = DropBridge('P_Modul_25_01:P_Modul_25_Bridge', 7, hinge, (0.0, -1.0), paddle=paddle)
        self.assertEqual((bridge.approach[0], bridge.approach[2]), (0.0, 22.5))
        actions = bridge.actions(SimpleNamespace(ball='Stone', at=(0.0, 1.0, 22.5)))
        self.assertEqual([label for label, _ in actions], ['turn arm'] * 3)
        self.assertEqual(actions[0][1][1], 'steer 120 0 0,34.5,,rush')
        self.assertEqual(bridge.actions(SimpleNamespace(ball='Stone', at=(20.0, 1.0, 36.0))), [])
        self.assertEqual(bridge.actions(SimpleNamespace(ball='Paper', at=(0.0, 1.0, 22.5))), [])

    def test_a_search_that_loses_nearly_every_try_got_nowhere(self):
        def seeker(left, *came):
            nodes = {i: SimpleNamespace(left=l, came=c) for i, (l, c) in enumerate(came)}
            return SimpleNamespace(root=SimpleNamespace(left=left), nodes=nodes)

        self.assertTrue(Solver._got_nowhere(seeker(200.0, (198.0, {'new': 5}))))
        self.assertTrue(Solver._got_nowhere(seeker(
            200.0, (200.0, {'lost': 300, 'new': 20}), (132.0, {'lost': 40, 'crashed': 2}),
        )))
        self.assertFalse(Solver._got_nowhere(seeker(
            200.0, (200.0, {'lost': 100, 'new': 40}), (132.0, {'stalled': 30}),
        )))

    def test_a_failed_pool_command_is_a_lost_try_not_a_broken_pool(self):
        from ballance.autoplay.pool import JobFailed
        from ballance.autoplay.seek import _lost_try

        self.assertTrue(_lost_try(JobFailed({'job': 1, 'ok': False, 'error': 'command_failed'})))
        self.assertFalse(_lost_try(JobFailed({'job': 1, 'ok': False, 'error': 'invalid_setup'})))
        self.assertFalse(_lost_try(ValueError('pool branch is closed')))

    def test_lift_walls_are_pushed_off_from_its_middle_and_it_counts_once_it_rises(self):
        from ballance.core.obj import Triangle
        from ballance.extract.scene import SceneObject

        def piece(name, at):
            return SceneObject(f'P_Modul_03_01:{name}', [], [Triangle('', [at, at, at], [], [])], at)

        centre = (20.0, 1.0, 20.0)
        pieces = {1: piece('P_Modul_03_Floor', centre), 2: piece('P_Modul_03_Gate', (20.0, 3.0, 11.5))}
        pieces.update({3 + k: piece(f'P_Modul_03_Wall0{k + 1}', at) for k, at in enumerate(
            [(26.0, 4.0, 20.0), (20.0, 4.0, 28.5), (14.0, 4.0, 20.0)]
        )})
        state = SimpleNamespace(bodies={body: (p.name, p.at) for body, p in pieces.items()})
        ways = Ways(ground((10, 30, 0, 30, 0.0)))
        (lift,) = Solver._lifts(state, pieces, ways)
        self.assertEqual(lift.floor, 1)
        self.assertEqual([(round(x, 1), round(z, 1)) for x, z in lift.walls],
                         [(31.0, 20.0), (20.0, 31.0), (9.0, 20.0)])
        self.assertAlmostEqual(lift.gate[2], 7.5)

        (label, commands), = lift.actions(SimpleNamespace(ball='Wood', at=(20.5, 2.0, 7.5)))
        self.assertEqual(label, 'raise lift')
        self.assertEqual(commands[0], 'steer 120 0 20,20')
        self.assertEqual(commands[1:3], ('steer 90 0 31,20', 'steer 120 0 20,20'))
        self.assertEqual(commands[-1], 'step 300 0')
        self.assertEqual(lift.actions(SimpleNamespace(ball='Stone', at=(20.5, 2.0, 7.5))), [])
        self.assertFalse(lift.reached(SimpleNamespace(bodies={1: ('F', (20.0, 3.0, 20.0))})))
        self.assertTrue(lift.reached(SimpleNamespace(bodies={1: ('F', (20.0, 20.0, 20.0))})))

    def test_guide_and_seeker_respect_goal_balls_for_checkpoint_carryover(self):
        # Corridor with a Wood trafo at x=10; goal at x=20 disallows Stone via goal_balls.
        floor = ground((0, 22, 0, 5, 0.0))
        trafos = {'P_Trafo_Wood_01': (10.5, 2.0, 2.5)}
        g = Guide(Ways(floor, trafos=trafos), (20.5, 0.0, 2.5), goal_balls=frozenset({'Wood', 'Paper'}))
        steps = list(g.steps((2.5, 2.0, 2.5), 'Stone', 100.0))
        self.assertTrue(steps)
        # Path must transform from Stone to Wood before reaching the goal.
        self.assertEqual(steps[-1][2], 'Wood')

        # Seeker._arrived rejects checkpoint crossings with a disallowed ball, accepts allowed balls.
        seeker = Seeker.__new__(Seeker)
        seeker.objective = None
        seeker.base = g
        seeker.root = SimpleNamespace(state=State(0, 0, 0, False, 'Stone', (2.5, 2.0, 2.5), (0.0, 0.0, 0.0), {}, None))
        stone_cp = State(50, 0, 1, False, 'Stone', (20.5, 2.0, 2.5), (0.0, 0.0, 0.0), {}, None)
        wood_cp = State(50, 0, 1, False, 'Wood', (20.5, 2.0, 2.5), (0.0, 0.0, 0.0), {}, None)
        self.assertFalse(seeker._arrived(stone_cp))
        self.assertTrue(seeker._arrived(wood_cp))

    def test_seeker_closes_all_ready_and_finished_branches_on_pool_error(self):
        from unittest.mock import Mock
        from ballance.autoplay.pool import SimPool
        from ballance.autoplay.seek import Node

        pool = SimPool(None, 4)
        pool.close = Mock()
        state0 = State(0, 0, 0, False, 'Wood', (0.0, 0.0, 0.0), (0.0, 0.0, 0.0), {}, None)

        class FakeBranch:
            response_fd = None

            def __init__(self, fail=False):
                self.fail = fail
                self.closed = False
                self.state = state0
                pool.branches += 1

            def send(self, cmd):
                pass

            def receive(self):
                if self.fail:
                    raise ValueError('pool_unavailable')
                return state0

            def close(self):
                if not self.closed:
                    self.closed = True
                    pool.branches -= 1
                    if not pool.branches:
                        pool.close()

        root_sim = FakeBranch()
        seeker = object.__new__(Seeker)
        seeker.root_sim = root_sim
        seeker.root = Node(None, '', (), state0, (0,), 0.0, root_sim)
        seeker.nodes = {(0,): seeker.root}
        seeker.queue = [(0.0, 0, seeker.root)]
        seeker.tries = 0
        seeker.racing = False
        seeker.guides = {}
        seeker.guide = None
        branches = [FakeBranch(fail=False), FakeBranch(fail=True), FakeBranch(fail=False)]
        it = iter(branches)
        seeker.sim_of = lambda node: Mock(fork=lambda: next(it))
        seeker.options = lambda node: [
            ('a', ('step 1 0',), None, 'go', 0.0),
            ('b', ('step 2 0',), None, 'go', 0.0),
            ('c', ('step 3 0',), None, 'go', 0.0),
        ]
        seeker._take = lambda: [seeker.root]
        seeker.becoming = lambda state: 'Wood'
        seeker.supported = lambda at: True
        seeker._stirring = lambda a, b: False

        with self.assertRaisesRegex(ValueError, 'pool_unavailable'):
            seeker.seek(tries=10)
        self.assertTrue(all(b.closed for b in branches))
        root_sim.close()
        self.assertEqual(pool.branches, 0)
        pool.close.assert_called_once()

    def test_parallel_pool_seek_merges_out_of_order_completions_deterministically(self):
        from unittest.mock import Mock
        from ballance.autoplay.pool import PoolSim, SimPool
        from ballance.autoplay.seek import Node

        def snap(frame, x, finished=False):
            return dict(
                frame=frame,
                gameplay=dict(deaths=0, checkpoints=0, finished=finished),
                ball=dict(name='Ball_Wood', position=[x, 1.0, 0.0], velocity=[0.0, 0.0, 0.0]),
            )

        pool = SimPool(None, 16)
        pool.close = Mock()
        next_job = [0]
        next_node = [1]
        job_cmds = {}
        ops = []

        def fake_request(op, **args):
            ops.append(op)
            if op == 'root':
                return dict(node=1, state=snap(0, 0.0))
            if op == 'submit_batch':
                out = []
                for idx, item in enumerate(args['items']):
                    next_job[0] += 1
                    jid = next_job[0]
                    job_cmds[jid] = item['commands'][0]
                    out.append(dict(job=jid, worker=idx))
                return dict(jobs=out)
            if op == 'wait_any':
                # Complete the LAST job in the wait list first (strictly reversed order).
                jid = args['jobs'][-1]
                cmd = job_cmds.pop(jid)
                next_node[0] += 1
                if cmd == 'step 1 0':
                    st = snap(10, 4.0)
                elif cmd == 'step 2 0':
                    st = snap(12, 8.0)
                elif cmd == 'step 3 0':
                    st = snap(15, 12.0, finished=True)
                else:
                    st = snap(20, 16.0)
                return dict(results=[dict(job=jid, ok=True, node=next_node[0], state=st)])
            return {}

        pool.request = Mock(side_effect=fake_request)
        root_sim = PoolSim(pool, snap(0, 0.0))

        seeker = object.__new__(Seeker)
        seeker.root_sim = root_sim
        seeker.root = Node(None, 'start', (), root_sim.state, (0, 0, 0, 'Wood', frozenset()), 10.0, root_sim)
        seeker.nodes = {seeker.root.key: seeker.root}
        seeker.queue = [(10.0, 0, seeker.root)]
        seeker.pushed = 1
        seeker.tries = 0
        seeker.frames = 0
        seeker.racing = False
        seeker.best = None
        seeker.objective = None
        seeker.turn = 8
        seeker.at_once = 64
        seeker.guides = {}
        seeker.guide = None
        seeker.base = Mock(goal_balls=None)
        seeker.options = lambda node: [
            ('first', ('step 1 0',), 0.0, '', ()),
            ('multi', ('step 2 0', 'step 3 0'), 0.0, '', ()),
            ('third', ('step 4 0',), 0.0, '', ()),
        ]
        seeker._take = lambda: [seeker.root]
        seeker.becoming = lambda state: 'Wood'
        seeker.supported = lambda at: True
        seeker._stirring = lambda a, b: False
        seeker._let_go = lambda: None

        seen_order = []

        def fake_end(attempt, *, discard=None):
            seen_order.append((attempt.label, list(attempt.commands), attempt.sim.state.frame))
            if attempt.sim.state.finished:
                return Node(attempt.parent, attempt.label, tuple(attempt.commands),
                            attempt.sim.state, ('goal',), 0.0, attempt.sim, done=True)
            if discard is not None:
                discard.append(attempt.sim)
            else:
                attempt.sim.close()
            return None

        seeker._end = fake_end
        seeker._push = lambda node: None

        goal = seeker.seek(tries=10)
        self.assertIsNotNone(goal)
        self.assertEqual(goal.label, 'multi')
        # Despite reverse completion order, _end() saw exact launch order.
        self.assertEqual(
            seen_order,
            [
                ('first', ['step 1 0'], 10),
                ('multi', ['step 2 0', 'step 3 0'], 15),
                ('third', ['step 4 0'], 20),
            ],
        )
        self.assertIn('submit_batch', ops)
        self.assertIn('wait_any', ops)
        self.assertIn('release_batch', ops)
        goal.sim.close()
        root_sim.close()
        self.assertEqual(pool.branches, 0)
        pool.close.assert_called_once()


class RouteOptimizationTests(unittest.TestCase):
    def test_guide_min_distance_tighter_on_u_turn_and_admissible(self):
        # U-shaped corridor: start at (2, 0, 2), goes east to x=40, north to z=16, west to x=2.
        # Straight-line Euclidean distance from (2.5, 2, 2.5) to (2.5, 0, 16.5) is ~14,
        # while the shortest walkable track around the U-turn is ~90 units!
        u_terrain = ground(
            (0, 42, 0, 4, 0.0),    # south arm
            (38, 42, 0, 18, 0.0),  # east turn
            (0, 42, 14, 18, 0.0),  # north arm
        )
        # Ensure gap between arms is wide enough that no short flight crosses at low height,
        # OR check that min_distance >= euclid and strictly beats euclid when no direct roll exists.
        goal = (2.5, 0.0, 16.5)
        guide = Guide(u_terrain, goal)
        guide.start_from((2.5, 2.0, 2.5), 'Wood')
        start = (2.5, 2.0, 2.5)
        euclid = math.dist(start, goal)
        bound = guide.min_distance(start)
        self.assertGreaterEqual(bound, euclid)
        # Even if a flight bridges part of the gap or not, check a very wide U-turn (gap > 80 cells)
        wide_u = ground(
            (0, 100, 0, 4, 0.0),
            (96, 100, 0, 84, 0.0),
            (0, 100, 80, 84, 0.0),
        )
        wide_goal = (2.5, 0.0, 82.5)
        wide_guide = Guide(wide_u, wide_goal)
        wide_guide.start_from((2.5, 2.0, 2.5), 'Wood')
        wide_euclid = math.dist((2.5, 2.0, 2.5), wide_goal)
        wide_bound = wide_guide.min_distance((2.5, 2.0, 2.5))
        # Geodesic around wide U-turn is ~270 units vs Euclidean 80; discounted bound >> Euclidean.
        self.assertGreater(wide_bound, wide_euclid * 2.2)
        self.assertLess(wide_bound, 290.0)
        # Airborne far above ground must safely fall back to Euclidean.
        air = (2.5, 20.0, 2.5)
        self.assertAlmostEqual(wide_guide.min_distance(air), math.dist(air, wide_goal), places=6)
        # Empty ball string (hidden mid-trafo animation) must never raise KeyError.
        self.assertGreaterEqual(wide_guide.remaining((2.5, 2.0, 2.5), ''), NOWHERE)
        self.assertEqual(wide_guide.ahead((2.5, 2.0, 2.5), '', 10.0), [])
        self.assertEqual(wide_guide.steps((2.5, 2.0, 2.5), '', 10.0), [])
        wide_guide.origin = (wide_guide.node((2.5, 2.0, 2.5)), '')
        wide_guide._settle()
        # Momentum / undeployed blockers must safely fall back to Euclidean.
        wide_guide.ways.blockers = {'P_Modul_25_Bridge'}
        self.assertAlmostEqual(
            wide_guide.min_distance((2.5, 2.0, 2.5)), wide_euclid, places=6,
        )
        wide_guide.ways.blockers = set()

    def test_race_hopeless_geodesic_pruning_and_aligned_pareto_dominance(self):
        from ballance.autoplay.seek import RACE_FASTEST, Node

        wide_u = ground(
            (0, 100, 0, 4, 0.0),
            (96, 100, 0, 84, 0.0),
            (0, 100, 80, 84, 0.0),
        )
        wide_goal = (2.5, 0.0, 82.5)
        guide = Guide(wide_u, wide_goal)
        guide.start_from((2.5, 2.0, 2.5), 'Wood')

        seeker = Seeker.__new__(Seeker)
        seeker.guide = guide
        seeker.base = guide
        seeker.racing = True
        seeker.goal_pool = 1
        seeker.trafos = []
        seeker.began = {}
        seeker.began_turns = {}
        seeker.late = set()
        seeker.parts = {}
        seeker.restless = set()
        seeker.switches = {}
        seeker.pushers = {}
        seeker.oscillators = {}

        # Best arrived at frame 400. A state at start at frame 100 has Euclidean bound
        # 80 / 0.6 = 133 -> 233 < 400 (Euclidean CANNOT prune), but geodesic bound
        # ~230 / 0.6 = 383 -> 483 >= 400 (geodesic DOES prune!).
        best_state = State(400, 0, 1, False, 'Wood', wide_goal, (0.0, 0.0, 0.0), {}, None)
        seeker.best = Node(None, 'best', (), best_state, ('best',), 0.0, None)
        cand_state = State(100, 0, 0, False, 'Wood', (2.5, 2.0, 2.5), (0.3, 0.0, 0.0), {}, None)
        cand = Node(None, 'c', (), cand_state, ('c',), 0.0, None)
        cand.guide = guide
        self.assertLess(100 + math.dist(cand_state.at, wide_goal) / RACE_FASTEST, 400)
        self.assertTrue(seeker._hopeless(cand))

        # Velocity-aligned racing bands: sideways high speed lands in band 0, forward in band 2.
        fwd_state = State(100, 0, 0, False, 'Wood', (10.5, 2.0, 2.5), (0.45, 0.0, 0.0), {}, None)
        side_state = State(100, 0, 0, False, 'Wood', (10.5, 2.0, 2.5), (0.0, 0.0, 0.45), {}, None)
        k_fwd = seeker._key(fwd_state, guide)
        k_side = seeker._key(side_state, guide)
        self.assertEqual(k_fwd[5], 2)
        self.assertEqual(k_side[5], 0)

        # Pareto replacement: same frame + higher aligned velocity beats slower holder, and
        # the reverse is strictly False (cycle-free).
        slow = Node(None, 's', (), fwd_state, k_fwd, 0.0, None, aligned=0.40)
        fast = Node(None, 'f', (), fwd_state, k_fwd, 0.0, None, aligned=0.50)
        self.assertTrue(Seeker._race_beats(fast, slow))
        self.assertFalse(Seeker._race_beats(slow, fast))

    def test_seek_pipelined_deterministic_across_completion_orders(self):
        from unittest.mock import Mock
        from ballance.autoplay.pool import PoolSim, SimPool, _Handle
        from ballance.autoplay.seek import Node, commands

        def make_snap(frame, x, finished=False):
            return dict(
                frame=frame,
                gameplay=dict(deaths=0, checkpoints=0, finished=finished),
                ball=dict(name='Ball_Wood', position=[float(x), 2.0, 1.5], velocity=[0.2, 0.0, 0.0]),
            )

        def run_with_order(mode: str):
            pool = SimPool(None, 16)
            pool.close = Mock()
            node_states = {1: make_snap(0, 0)}
            jobs = {}
            next_node = 2
            next_job = 10

            def fake_request(op, **args):
                nonlocal next_node, next_job
                if op == 'root':
                    return dict(node=1, state=node_states[1])
                if op == 'submit_batch':
                    out = []
                    for i, item in enumerate(args['items']):
                        jid = next_job
                        next_job += 1
                        jobs[jid] = (item['node'], item['commands'][0])
                        out.append(dict(job=jid, worker=i % 16))
                    return dict(jobs=out)
                if op == 'wait_any':
                    jids = list(args['jobs'])
                    if mode == 'fifo':
                        chosen = jids[:1]
                    elif mode == 'reverse':
                        chosen = [jids[-1]]
                    elif mode == 'chunk_reverse':
                        chosen = list(reversed(jids))[: max(1, len(jids) // 2)]
                    else:
                        chosen = jids[len(jids) // 2 : len(jids) // 2 + 2]
                    results = []
                    for jid in chosen:
                        parent_nid, cmd = jobs.pop(jid)
                        pst = node_states[parent_nid]
                        _, df, dx = cmd.split()
                        nf = pst['frame'] + int(df)
                        nx = pst['ball']['position'][0] + int(dx)
                        fin = nx >= 6
                        nid = next_node
                        next_node += 1
                        st = make_snap(nf, nx, finished=fin)
                        node_states[nid] = st
                        results.append(dict(job=jid, ok=True, node=nid, state=st))
                    return dict(results=results)
                if op in ('release', 'release_batch', 'cancel'):
                    return {}
                raise AssertionError(op)

            pool.request = Mock(side_effect=fake_request)
            root_sim = PoolSim(pool, node_states[1], _Handle(1))

            dummy_guide = Mock(version=0, goal_balls=None)
            seeker = Seeker.__new__(Seeker)
            seeker.root_sim = root_sim
            seeker.root = Node(
                None, 'start', (), root_sim.state, (0, 0, 0, 'Wood', frozenset()), 10.0, root_sim,
                guide=dummy_guide,
            )
            seeker.nodes = {seeker.root.key: seeker.root}
            seeker.queue = []
            seeker.pushed = 0
            seeker.tries = 0
            seeker.frames = 0
            seeker.racing = False
            seeker.best = None
            seeker.arrivals = []
            seeker.objective = None
            seeker.turn = 3
            seeker.at_once = 32
            seeker.pipeline = True
            seeker.goal_pool = 1
            seeker.guides = {}
            seeker.guide = dummy_guide
            seeker.base = dummy_guide
            seeker.log = lambda msg: None
            seeker.greed = 2.5
            seeker.worth = lambda n: n.state.frame + (6.0 - n.state.at[0]) * 10.0 + n.rounds * 50.0
            seeker._push(seeker.root)
            seeker._fit = lambda n: None
            seeker.becoming = lambda st: 'Wood'
            seeker.supported = lambda at, guide=None: True
            seeker._stirring = lambda a, b, **kw: False
            seeker._let_go = lambda: None

            def fake_options(node):
                if node.rounds > 0:
                    return []
                return [
                    ('slow', ('step 20 1',), 0.0, '', ()),
                    ('fast', ('step 10 2',), 0.0, '', ()),
                    ('mid', ('step 14 1', 'step 8 2'), 0.0, '', ()),
                ]

            seeker.options = fake_options
            commits = []

            def fake_end(attempt, *, discard=None):
                st = attempt.sim.state
                key = (int(st.at[0]), 0, 0, 'Wood', frozenset())
                commits.append((attempt.parent.state.frame, int(attempt.parent.state.at[0]),
                                attempt.label, st.frame, int(st.at[0])))
                holder = seeker.nodes.get(key)
                if holder is not None and holder.state.frame <= st.frame:
                    if discard is not None:
                        discard.append(attempt.sim)
                    else:
                        attempt.sim.close()
                    return None
                node = Node(
                    attempt.parent, attempt.label, tuple(attempt.commands), st, key,
                    max(0.0, 6.0 - st.at[0]), attempt.sim, done=st.finished, guide=dummy_guide,
                )
                if holder is not None:
                    holder.held = False
                    if holder.sim is not None and holder is not seeker.root:
                        if discard is not None:
                            discard.append(holder.sim)
                        else:
                            holder.sim.close()
                        holder.sim = None
                seeker.nodes[key] = node
                return node

            seeker._end = fake_end
            goal = seeker.seek(tries=200)
            self.assertIsNotNone(goal)
            route = (goal.state.frame, commands(goal), list(commits), seeker.tries)
            seeker.close()
            root_sim.close()
            self.assertEqual(pool.branches, 0)
            pool.close.assert_called_once()
            return route

        baseline = run_with_order('fifo')
        for mode in ('reverse', 'chunk_reverse', 'middle'):
            self.assertEqual(run_with_order(mode), baseline, f'mismatch under {mode}')

    def test_refiner_coalesce_boundary_candidates_and_polish_improves_frame(self):
        from ballance.autoplay.refine import (
            CARDINAL_KEYS, DIAGONAL_KEYS, Refiner, _boundary_candidates, coalesce_steps,
        )
        from ballance.runtime.control import LEFT, UP

        self.assertEqual(
            coalesce_steps([f'step 4 {UP}', f'step 4 {UP}', f'step 4 {LEFT}', 'steer 20 0 1,1', f'step 4 {LEFT}']),
            [f'step 8 {UP}', f'step 4 {LEFT}', 'steer 20 0 1,1', f'step 4 {LEFT}'],
        )
        runs = [f'step 8 {UP}', f'step 8 {LEFT}']
        # Explicit diagonal=False must never emit dual-key combinations.
        cands_cardinal = _boundary_candidates(runs, 0, 2, diagonal=False)
        self.assertTrue(cands_cardinal)
        for cand in cands_cardinal:
            for cmd in cand:
                self.assertNotIn(int(cmd.split()[2]), DIAGONAL_KEYS)
        # Default diagonal=True allows simultaneous orthogonal dual-key apex blend (UP | LEFT).
        cands_diag = _boundary_candidates(runs, 0, 2)
        self.assertTrue(any(f'step 2 {UP | LEFT}' in c for c in cands_diag))

        # Toy physics where UP gives 1.2/f and LEFT gives 0.8/f (so shifting UP later saves frames
        # purely with cardinal keys), while opt-in diagonal UP|LEFT gives 1.5/f.
        class PolishSim:
            def __init__(self, frame=0, dist=0.0):
                self.dist = dist
                self.closed = False
                self.state = State(frame, 0, 0, dist >= 16.0, 'Wood', (dist, 2.0, 0.0), (0.0, 0.0, 0.0), {}, None)

            def fork(self):
                return PolishSim(self.state.frame, self.dist)

            def rebase(self):
                pass

            def send(self, cmd):
                self._pending = cmd

            def receive(self):
                return self.run(self._pending)

            def run(self, cmd):
                _, frames_s, mask_s = cmd.split()
                frames, mask = int(frames_s), int(mask_s)
                rate = 1.5 if mask == (UP | LEFT) else (1.2 if mask == UP else 0.8)
                f = self.state.frame
                d = self.dist
                for _ in range(frames):
                    f += 1
                    d += rate
                    if d >= 16.0:
                        break
                self.dist = d
                self.state = State(f, 0, 0, d >= 16.0, 'Wood', (d, 2.0, 0.0), (rate, 0.0, 0.0), {}, None)
                return self.state

            def close(self):
                self.closed = True

        with TemporaryDirectory() as tmp:
            ref_cardinal = Refiner(
                lambda: PolishSim(), [f'step 8 {UP}', f'step 8 {LEFT}'], Path(tmp),
                log=lambda _: None, diagonal=False,
            )
            self.assertFalse(ref_cardinal.diagonal)
            self.assertEqual(ref_cardinal.keys, CARDINAL_KEYS)
            pol_card, frame_card = ref_cardinal.polish(scales=(4, 2, 1))
            self.assertIsNotNone(frame_card)
            self.assertLess(frame_card, 16)
            for cmd in pol_card:
                self.assertNotIn(int(cmd.split()[2]), DIAGONAL_KEYS)

            ref_default = Refiner(
                lambda: PolishSim(), [f'step 8 {UP}', f'step 8 {LEFT}'], Path(tmp),
                log=lambda _: None,
            )
            self.assertTrue(ref_default.diagonal)
            pol_diag, frame_diag = ref_default.polish(scales=(4, 2, 1))
            self.assertIsNotNone(frame_diag)
            self.assertLess(frame_diag, frame_card)
            self.assertTrue(any(f' {UP | LEFT}' in c for c in pol_diag))

        # Regression test: when _polish_leg crosses target_cp early (before the final command),
        # trailing unexecuted commands must be truncated so independent replay matches w_sim.
        class EarlyCpSim:
            def __init__(self, frame=0, dist=0.0, cp=0):
                self.dist = dist
                self.state = State(frame, 0, cp, False, 'Wood', (dist, 2.0, 0.0), (0.0, 0.0, 0.0), {}, None)

            def fork(self):
                return EarlyCpSim(self.state.frame, self.dist, self.state.checkpoints)

            def send(self, cmd):
                self._pending = cmd

            def receive(self):
                return self.run(self._pending)

            def run(self, cmd):
                _, frames_s, mask_s = cmd.split()
                frames, mask = int(frames_s), int(mask_s)
                rate = 2.0 if mask == UP else 0.5
                f, d, cp = self.state.frame, self.dist, self.state.checkpoints
                for _ in range(frames):
                    f += 1
                    d += rate
                    if cp == 0 and d >= 10.0:
                        cp = 1
                        break
                self.dist = d
                self.state = State(f, 0, cp, False, 'Wood', (d, 2.0, 0.0), (rate, 0.0, 0.0), {}, None)
                return self.state

            def close(self):
                pass

        with TemporaryDirectory() as tmp:
            # Baseline: step 4 UP (d=8) + step 4 LEFT (d=10 at frame 8).
            # Shift UP by +2 -> step 6 UP reaches cp=1 at frame 5 (inside command 0);
            # trailing step 2 LEFT must NOT leak into the polished sector commands!
            start_cp = EarlyCpSim()
            ref_cp = Refiner(lambda: EarlyCpSim(), [], Path(tmp), log=lambda _: None)
            res = ref_cp._polish_leg(
                start_cp, [f'step 4 {UP}', f'step 4 {LEFT}'], 8, target_cp=1, scales=(2, 1),
            )
            self.assertIsNotNone(res)
            w_sim, w_cmds, w_frame = res
            self.assertEqual(w_frame, 5)
            self.assertEqual(len(w_cmds), 1)
            # Independent replay must land at the exact same frame & position as w_sim.
            replay = EarlyCpSim()
            for cmd in w_cmds:
                replay.run(cmd)
            self.assertEqual(replay.state.frame, w_sim.state.frame)
            self.assertEqual(replay.state.at, w_sim.state.at)
            self.assertEqual(replay.state.checkpoints, 1)
            w_sim.close()
            start_cp.close()

    def test_eval_tails_batched_early_cp_followed_by_death_still_wins(self):
        from unittest.mock import Mock
        from ballance.autoplay.pool import PoolSim, SimPool, _Handle
        from ballance.autoplay.refine import Refiner

        def snap(frame, cp=0, deaths=0):
            return dict(
                frame=frame,
                gameplay=dict(deaths=deaths, checkpoints=cp, finished=False),
                ball=dict(name='Ball_Wood', position=[float(frame), 2.0, 0.0],
                          velocity=[0.5, 0.0, 0.0]),
            )

        pool = SimPool(None, 8)
        pool.close = Mock()
        jobs = {}
        next_job = 10
        next_node = 2

        def fake_request(op, **args):
            nonlocal next_job, next_node
            if op == 'root':
                return dict(node=1, state=snap(0))
            if op == 'submit_batch':
                out = []
                for idx, item in enumerate(args['items']):
                    jid = next_job
                    next_job += 1
                    jobs[jid] = list(item['commands'])
                    out.append(dict(job=jid, worker=idx))
                return dict(jobs=out)
            if op == 'wait_any':
                res = []
                for jid in args['jobs']:
                    cmds = jobs.pop(jid)
                    next_node += 1
                    # Multi-command chunk: cmd 0 crosses cp=1 at frame 10, cmd 1 dies at frame 20!
                    if len(cmds) >= 2:
                        st = snap(20, cp=1, deaths=1)
                    else:
                        st = snap(10, cp=1, deaths=0)
                    res.append(dict(job=jid, ok=True, node=next_node, state=st))
                return dict(results=res)
            if op == 'submit':
                jid = next_job
                next_job += 1
                jobs[jid] = list(args['commands'])
                return dict(job=jid, worker=0)
            if op == 'wait':
                cmds = jobs.pop(args['job'])
                next_node += 1
                # Exact replay: first command reaches cp=1 cleanly at frame 10!
                st = snap(10, cp=1, deaths=0) if cmds[0] == 'step 10 1' else snap(20, cp=1, deaths=1)
                return dict(ok=True, node=next_node, state=st)
            if op in ('release', 'release_batch', 'cancel'):
                return {}
            raise AssertionError(op)

        pool.request = Mock(side_effect=fake_request)
        root_sim = PoolSim(pool, snap(0), _Handle(1))
        with TemporaryDirectory() as tmp:
            ref = Refiner(lambda: root_sim, [], Path(tmp), log=lambda _: None)
            # frame_limit=300 gives safe_budget=120, batching the first 2 commands together.
            results, win_idx, win_sim, win_used = ref._eval_tails(
                root_sim,
                [['step 10 1', 'step 10 4', 'step 10 1']],
                target_cp=1,
                frame_limit=300,
                keep_best_sim=True,
            )
            self.assertEqual(results, [10])
            self.assertEqual(win_idx, 0)
            self.assertEqual(win_used, 1)
            self.assertIsNotNone(win_sim)
            win_sim.close()
        root_sim.close()
        self.assertEqual(pool.branches, 0)
        pool.close.assert_called_once()

    def test_sector_beam_dp_prefers_fast_exit_that_wins_next_sector(self):
        from ballance.autoplay.solve import Leg, Solver, _SectorCandidate, _select_sector_frontier

        live_sims = []

        class TrackSim:
            def __init__(self, frame: int, vx: float, finished: bool = False):
                self.state = State(
                    frame, 0, 1, finished, 'Wood', (10.0, 2.0, 0.0), (vx, 0.0, 0.0), {}, None,
                )
                self.opening = ['step 1 0']
                self.closed = False
                live_sims.append(self)

            def rebase(self):
                pass

            def close(self):
                self.closed = True

        # Unit test _select_sector_frontier directly: fastest arrival + highest aligned exit kept.
        s1 = TrackSim(100, 0.05)
        s2 = TrackSim(110, 0.50)  # +10f slower, but huge +X exit velocity!
        s3 = TrackSim(105, 0.02)  # slow AND later -> dropped
        kept = _select_sector_frontier(
            [
                _SectorCandidate([], s1, 100, False, s1.state),
                _SectorCandidate([], s2, 110, False, s2.state),
                _SectorCandidate([], s3, 105, False, s3.state),
            ],
            width=2,
            next_dir=(1.0, 0.0),
        )
        self.assertEqual([c.frame for c in kept], [100, 110])
        self.assertTrue(s3.closed)
        for c in kept:
            c.close()

        # End-to-end 2-sector Solver.solve(sector_beam=2):
        # Sector 1 returns two exits: slow-exit at frame 100 (vx=0.05) and fast-exit at frame 110 (vx=0.50).
        # Sector 2 takes 160f from slow-exit (total 260), but only 110f from fast-exit (total 220)!
        live_sims.clear()
        solver = Solver.__new__(Solver)
        solver.level = 1
        solver.goals = ['PC_TwoFlames_01', 'PE_Balloon_01']
        solver.sector_beam = 2
        solver.log = lambda _: None
        solver._terrain_search = False
        solver._start = lambda sector, ball: TrackSim(0, 0.0)
        solver._needs_material_change = lambda first, sim: False
        solver._next_sector_dir = lambda sector, state=None: (1.0, 0.0) if sector == 1 else None

        def fake_find_candidates(sector, sim, at_cp, **kw):
            if sector == 1:
                e_slow = TrackSim(100, 0.05)
                e_fast = TrackSim(110, 0.50)
                return [
                    (Leg(1, 'Wood', ['s1_slow'], ['s1_slow'], 100, 10, 0.1, 100, 100), e_slow),
                    (Leg(1, 'Wood', ['s1_fast'], ['s1_fast'], 110, 10, 0.1, 110, 110), e_fast),
                ]
            dur = 110 if sim.state.velocity[0] >= 0.4 else 160
            fin = TrackSim(sim.state.frame + dur, 0.3, finished=True)
            return [(Leg(2, 'Wood', [f's2_{dur}'], [f's2_{dur}'], dur, 10, 0.1, dur, dur), fin)]

        solver._find_leg_candidates = fake_find_candidates
        sol = solver.solve(first=1, last=2, sector_beam=2)
        self.assertTrue(sol.finished)
        self.assertEqual(sol.frame, 220)
        self.assertEqual([leg.commands for leg in sol.legs], [['s1_fast'], ['s2_110']])
        # Every single TrackSim created during the solve must be closed cleanly (zero leaks).
        self.assertTrue(all(s.closed for s in live_sims))

    def test_try_mechanisms_direct_arrival_populates_attempt_fields(self):
        from collections import deque
        from ballance.autoplay.seek import Node

        terrain = ground((0, 12, 0, 4, 0.0))
        guide = Guide(terrain, (10.5, 0.0, 1.5))
        start_state = State(0, 0, 0, False, 'Wood', (1.5, 2.0, 1.5), (0.0, 0.0, 0.0), {}, None)
        goal_state = State(45, 0, 1, False, 'Wood', (10.5, 2.0, 1.5), (0.2, 0.0, 0.0), {}, None)

        class FakeSim:
            def __init__(self, st):
                self.state = st
                self.closed = False

            def fork(self):
                return FakeSim(self.state)

            def close(self):
                self.closed = True

        class FakeSeeker:
            def __init__(self, sim):
                self.root_sim = sim
                self.root = Node(None, 'start', (), sim.state, ('start',), 0.0, sim)
                self.nodes = {('start',): self.root}
                self.tries = 7
                self.objective = ReachFloor('switch_part', (5.5, 0.0, 1.5))

            def seek(self, cap):
                goal_sim = FakeSim(goal_state)
                n = Node(
                    self.root, 'clear_1', ('steer 30 0 10.5,1.5',),
                    goal_state, ('clear_1',), 0.0, goal_sim, done=True,
                )
                self.nodes[('clear_1',)] = n
                return n

            def close(self, keep=None, keep_set=()):
                for node in self.nodes.values():
                    if node is not keep and node not in keep_set and node.sim is not None:
                        node.sim.close()
                        node.sim = None

        sim = FakeSim(start_state)
        solver = Solver.__new__(Solver)
        solver.goals = ['PC_TwoFlames_01']
        solver.ground = SimpleNamespace(marks={'PC_TwoFlames_01': (10.5, 0.0, 1.5)})
        solver.log = lambda _: None
        solver.ways = lambda there: guide.ways
        created_seekers = []

        def fake_seeker(sector, there, entry, n, *, retry=False, guide=None, objective=None):
            sk = FakeSeeker(entry)
            created_seekers.append(sk)
            return sk

        solver._seeker = fake_seeker
        pending = deque([ReachFloor('switch_part', (5.5, 0.0, 1.5))])
        attempt = solver._try_mechanisms(
            1, start_state, sim, tries=100, at_checkpoint=False, prepared=(pending, [], []),
        )
        self.assertIsNotNone(attempt)
        self.assertEqual(attempt.extra_goals, [])
        self.assertEqual(attempt.approach, [])
        self.assertEqual(attempt.approach_labels, [])
        self.assertIsNone(attempt.entry)
        self.assertEqual(attempt.prior_tries, 0)
        self.assertIsNone(attempt.seeker.objective)
        attempt.close()

    def test_make_legs_shortens_all_selected_exits(self):
        from ballance.autoplay.seek import Node

        class DummySim:
            def __init__(self):
                self.closed = False

            def close(self):
                self.closed = True

        s0 = State(0, 0, 0, False, 'Wood', (1.0, 2.0, 1.0), (0.0, 0.0, 0.0), {}, None)
        s1 = State(100, 0, 1, False, 'Wood', (10.0, 2.0, 1.0), (0.1, 0.0, 0.0), {}, None)
        s2 = State(115, 0, 1, False, 'Wood', (10.0, 2.0, 1.0), (0.4, 0.0, 0.0), {}, None)
        sim1, sim2 = DummySim(), DummySim()
        root = Node(None, 'start', (), s0, ('start',), 0.0, DummySim())
        n1 = Node(root, 'exit1', ('cmd1',), s1, ('exit1',), 0.0, sim1, done=True)
        n2 = Node(root, 'exit2', ('cmd2',), s2, ('exit2',), 0.0, sim2, done=True)
        shortened_nodes = []

        class SpySeeker:
            def __init__(self):
                self.tries = 5

            def select_exits(self, keep_k, next_dir=None):
                return [n1, n2]

            def close(self, keep=None, keep_set=()):
                pass

            def shorten(self, node):
                shortened_nodes.append(node)
                faster_state = State(
                    node.state.frame - 10, 0, 1, False, 'Wood',
                    node.state.at, node.state.velocity, {}, None,
                )
                return Node(root, node.label, node.commands, faster_state, node.key, 0.0, DummySim(), done=True)

        from ballance.autoplay.solve import _Attempt
        solver = Solver.__new__(Solver)
        attempt = _Attempt(SpySeeker(), goal=n1)
        legs = solver._make_legs(1, s0, attempt, race=False, shorten=True, keep_k=2)
        self.assertEqual(len(legs), 2)
        self.assertEqual(shortened_nodes, [n1, n2])
        self.assertEqual([leg.frames for leg, _ in legs], [90, 105])
        self.assertTrue(sim1.closed)
        self.assertTrue(sim2.closed)
        self.assertIsNone(n1.sim)
        self.assertIsNone(n2.sim)
        attempt.close()

    def test_seeker_sure_and_shorten_use_pool_probe_commands_many(self):
        from unittest.mock import Mock
        from ballance.autoplay.pool import PoolSim, SimPool, _Handle
        from ballance.autoplay.seek import Node, Step

        def snap(frame, x, deaths=0, checkpoints=0):
            return dict(
                frame=frame,
                gameplay=dict(deaths=deaths, checkpoints=checkpoints, finished=False),
                ball=dict(name='Ball_Wood', position=[float(x), 2.0, 0.0],
                          velocity=[0.5, 0.0, 0.0]),
            )

        terrain = ground((0, 30, 0, 4, 0.0))
        guide = Guide(terrain, (20.5, 0.0, 1.5))

        pool = SimPool(None, 4)
        pool.close = Mock()
        actions_seen = []
        jobs = {}
        next_job = 10
        next_node = 2

        def fake_eval_cmds(node, cmds):
            # Step 0 starts near x=1.5; 'cut'/'rush' jumps directly to x=21.0 at frame 40,
            # while slow step 'go_slow' advances +10 per command cleanly.
            x = 1.5 if node == 1 else (11.5 if node == 2 else 1.5)
            f = 0 if node == 1 else (20 if node == 2 else 0)
            cp = 0
            deaths = 0
            for cmd in cmds:
                if 'die' in cmd:
                    deaths += 1
                elif 'rush' in cmd or 'cut' in cmd:
                    f += 30
                    x += 20.0
                elif cmd.startswith('step '):
                    cnt = int(cmd.split()[1])
                    f += cnt
                    x += 0.2 * cnt
                elif 'steer' in cmd:
                    f += 20
                    x += 10.0
                if x >= 20.0:
                    cp = 1
            return snap(f, x, deaths=deaths, checkpoints=cp)

        def fake_request(op, **args):
            nonlocal next_job, next_node
            if op == 'root':
                return dict(node=1, state=snap(0, 1.5))
            if op == 'submit_batch':
                out = []
                for idx, item in enumerate(args['items']):
                    actions_seen.append(item['action'])
                    jid = next_job
                    next_job += 1
                    jobs[jid] = item
                    out.append(dict(job=jid, worker=idx % 4))
                return dict(jobs=out)
            if op == 'wait_any':
                res = []
                for jid in args['jobs']:
                    item = jobs.pop(jid)
                    st = fake_eval_cmds(item['node'], item['commands'])
                    if item['action'] == 'probe':
                        res.append(dict(job=jid, ok=True, state=st))
                    else:
                        next_node += 1
                        res.append(dict(job=jid, ok=True, node=next_node, state=st))
                return dict(results=res)
            if op == 'submit':
                actions_seen.append(args['action'])
                jid = next_job
                next_job += 1
                jobs[jid] = dict(node=args['node'], commands=args['commands'])
                return dict(job=jid, worker=0)
            if op == 'wait':
                item = jobs.pop(args['job'])
                next_node += 1
                return dict(ok=True, node=next_node, state=fake_eval_cmds(item['node'], item['commands']))
            if op in ('release', 'release_batch', 'cancel'):
                return {}
            raise AssertionError(op)

        pool.request = Mock(side_effect=fake_request)
        root_sim = PoolSim(pool, snap(0, 1.5), _Handle(1))
        seeker = Seeker.__new__(Seeker)
        seeker.seed = 1
        seeker.tries = 0
        seeker.at_once = 8
        seeker.objective = None
        seeker.base = guide
        seeker.guide = guide
        seeker.guides = {(): guide}
        seeker.began = {}
        seeker.turns = {}
        seeker.parts = {}
        seeker.switches = {}
        seeker.pushers = {}
        seeker.restless = set()
        seeker.oscillators = {}
        seeker.trafos = []
        seeker.goal_pool = 1
        seeker.racing = False
        seeker.root_sim = root_sim
        seeker.root = Node(None, 'start', (), root_sim.state, ('start',), 0.0, root_sim)
        seeker.nodes = {('start',): seeker.root}
        seeker.arrivals = []
        seeker.moved = lambda st: ()
        seeker.lies = lambda moved: ()
        seeker.guided = lambda st, cells, rush=False, tight=False, pace=1.0: (
            ['steer 30 0 20.5,1.5,,rush'] if rush else ['steer 50 0 11.5,1.5']
        )

        # Build a 3-step goal path arriving at frame 60, then verify sure() + shorten() use action='probe'.
        n1 = seeker._node(seeker.root, 's1', ('steer 20 0 11.5,1.5',), _state(snap(20, 11.5)), None)
        n2 = seeker._node(n1, 's2', ('steer 20 0 16.5,1.5',), _state(snap(40, 16.5)), None)
        n3 = seeker._node(n2, 's3', ('steer 20 0 20.5,1.5',), _state(snap(60, 20.5, checkpoints=1)), None)
        n3.done = True

        sure_ok = seeker.sure(n3, times=4)
        self.assertEqual(sure_ok, 4)
        self.assertIn('probe', actions_seen)
        self.assertNotIn('advance', actions_seen)

        actions_seen.clear()
        shorter = seeker.shorten(n3, passes=1)
        self.assertIn('probe', actions_seen)
        self.assertLess(shorter.state.frame, 60)
        self.assertEqual(shorter.commands, ('steer 30 0 20.5,1.5,,rush',))
        if shorter.sim is not None:
            shorter.sim.close()
        root_sim.close()
        pool.close.assert_called_once()

    def test_refiner_score_probe_prefers_fast_checkpoint_and_aligned_exit(self):
        from ballance.autoplay.refine import Refiner
        from ballance.runtime.control import Probe

        with TemporaryDirectory() as tmp:
            ref = Refiner(lambda: None, [], Path(tmp), log=lambda _: None)
            ref.road = [(float(i), 2.0, 0.0) for i in range(40)]
            cp_k = 10.0
            exit_dir = (1.0, 0.0)
            target_at = (39.0, 2.0, 0.0)
            target_vel = (0.5, 0.0, 0.0)

            # after-phase checkpoint hit right at cp_k (prog=10) beats a non-cp probe with larger prog (18)!
            p_after_cp = Probe(1, 100, 0, 1, False, (10.0, 2.0, 0.0), 0.25, velocity=(0.25, 0.0, 0.0))
            p_missed_far = Probe(1, 120, 0, 0, False, (18.0, 2.0, 0.0), 0.40, velocity=(0.40, 0.0, 0.0))
            sc_cp = ref._score_probe(
                p_after_cp, 8.0, 39.0, target_at, target_vel, True, False,
                target_cp=1, cp_k=cp_k, exit_dir=exit_dir, branch_frame=80, step_hold=8,
            )
            sc_miss = ref._score_probe(
                p_missed_far, 8.0, 39.0, target_at, target_vel, True, False,
                target_cp=1, cp_k=cp_k, exit_dir=exit_dir, branch_frame=80, step_hold=8,
            )
            self.assertGreater(sc_cp, sc_miss)
            self.assertEqual(sc_cp, (True, -100.0, 0.25))

            # hold-phase checkpoint hit (prog > cp_k + 3.0) scores by -(branch_frame + step_hold).
            p_hold_cp = Probe(1, 200, 0, 1, False, (16.0, 2.0, 0.0), 0.30, velocity=(0.30, 0.0, 0.0))
            sc_hold = ref._score_probe(
                p_hold_cp, 8.0, 39.0, target_at, target_vel, True, False,
                target_cp=1, cp_k=cp_k, exit_dir=exit_dir, branch_frame=80, step_hold=8,
            )
            self.assertEqual(sc_hold, (True, -88.0, 16.0))
            self.assertGreater(sc_hold, sc_cp)

            # Equal-frame after-phase hits tie-break by exit_dir alignment (when velocity non-zero),
            # and fall back to probe.speed when velocity is zero.
            p_aligned = Probe(1, 100, 0, 1, False, (10.0, 2.0, 0.0), 0.50, velocity=(0.45, 0.0, 0.1))
            p_cross = Probe(4, 100, 0, 1, False, (10.0, 2.0, 0.0), 0.50, velocity=(0.10, 0.0, 0.45))
            sc_a = ref._score_probe(
                p_aligned, 8.0, 39.0, target_at, target_vel, True, False,
                target_cp=1, cp_k=cp_k, exit_dir=exit_dir, branch_frame=80, step_hold=8,
            )
            sc_c = ref._score_probe(
                p_cross, 8.0, 39.0, target_at, target_vel, True, False,
                target_cp=1, cp_k=cp_k, exit_dir=exit_dir, branch_frame=80, step_hold=8,
            )
            self.assertGreater(sc_a, sc_c)

            p_zero_vel = Probe(1, 100, 0, 1, False, (10.0, 2.0, 0.0), 0.42)
            sc_zv = ref._score_probe(
                p_zero_vel, 8.0, 39.0, target_at, target_vel, True, False,
                target_cp=1, cp_k=cp_k, exit_dir=exit_dir, branch_frame=80, step_hold=8,
            )
            self.assertEqual(sc_zv, (True, -100.0, 0.42))

    def test_refiner_pick_beam_candidates_preserves_parallel_parents_and_dedups_endpoints(self):
        from ballance.autoplay.refine import Refiner
        from ballance.runtime.control import DOWN, LEFT, Probe, RIGHT, UP

        with TemporaryDirectory() as tmp:
            ref = Refiner(lambda: None, [], Path(tmp), log=lambda _: None, beam=3)
            # Parent 0 pressing UP leads cleanly.
            p0_up = Probe(UP, 100, 0, 0, False, (10.0, 2.0, 0.0), 0.5, velocity=(0.5, 0.0, 0.0))
            # Parent 1 pressing UP reaches a meaningfully distinct endpoint (z=2.0) nearly tied in score!
            p1_up_distinct = Probe(UP, 100, 0, 0, False, (9.5, 2.0, 2.0), 0.48, velocity=(0.45, 0.0, 0.1))
            # Parent 1 pressing UP+RIGHT is near-identical to p0_up -> should be deduped while distinct exists.
            p1_dup = Probe(UP | RIGHT, 100, 0, 0, False, (10.2, 2.0, 0.1), 0.49, velocity=(0.49, 0.0, 0.0))
            # Parent 0 pressing LEFT is another distinct third slot; DOWN is bad.
            p0_left = Probe(LEFT, 100, 0, 0, False, (9.0, 2.0, -2.2), 0.40, velocity=(0.35, 0.0, -0.1))
            p0_down = Probe(DOWN, 100, 0, 0, False, (2.0, 2.0, 0.0), 0.05, velocity=(0.05, 0.0, 0.0))

            scored = [
                ((False, 10.0, 0.50), 0.0, 0, UP, p0_up),
                ((False, 9.8, 0.49), 0.1, 1, UP | RIGHT, p1_dup),
                ((False, 9.5, 0.48), 0.5, 1, UP, p1_up_distinct),
                ((False, 8.8, 0.40), 0.8, 0, LEFT, p0_left),
                ((False, 1.5, 0.05), 0.0, 0, DOWN, p0_down),
            ]
            picks = ref._pick_beam_candidates(scored)
            picked_pairs = [(bi, ki) for bi, ki, _ in picks]
            self.assertEqual(len(picks), 3)
            self.assertIn((0, UP), picked_pairs)
            self.assertIn((1, UP), picked_pairs)
            self.assertNotIn((1, UP | RIGHT), picked_pairs)
            self.assertNotIn((0, DOWN), picked_pairs)

    def test_refiner_drive_sectors_preserves_push_sector_and_falls_back_to_incumbent(self):
        from ballance.autoplay.refine import Refiner
        from ballance.runtime.control import DOWN, Probe, UP

        class TwoSectorSim:
            def __init__(self, frame=0, x=0.0, cp=0, deaths=0, finished=False, *, stall_s2=False):
                self.state = State(frame, deaths, cp, finished, 'Wood', (x, 2.0, 0.0), (0.3, 0.0, 0.0), {}, None)
                self.stall_s2 = stall_s2
                self._queue: list[State] = []

            def rebase(self):
                pass

            def fork(self):
                return TwoSectorSim(
                    self.state.frame, self.state.at[0], self.state.checkpoints,
                    self.state.deaths, self.state.finished, stall_s2=self.stall_s2,
                )

            def _apply(self, cmd: str) -> State:
                f, (x, y, z) = self.state.frame, self.state.at
                cp, d, fin = self.state.checkpoints, self.state.deaths, self.state.finished
                if cmd == 's1_slow':
                    f, x, cp = f + 60, 20.0, 1
                elif cmd == 'steer 40 0 40,0,,push:10':
                    f, x, fin = f + 50, 40.0, True
                elif cmd == 's2_slow':
                    f, x, fin = f + 60, 40.0, True
                elif cmd.startswith('step '):
                    _, cnt_s, mask_s = cmd.split()
                    cnt, mask = int(cnt_s), int(mask_s)
                    if cp >= 1 and self.stall_s2:
                        # Beam driving stalls/dies on sector 2 so incumbent fallback must kick in!
                        f += cnt
                        d += 1
                    else:
                        step_dx = (5.0 if mask == UP else 0.2) * cnt / 8.0
                        x += step_dx
                        f += cnt
                        if cp == 0 and x >= 20.0:
                            cp = 1
                        if cp >= 1 and x >= 40.0:
                            fin = True
                self.state = State(f, d, cp, fin, 'Wood', (x, y, z), (0.5, 0.0, 0.0), {}, None)
                return self.state

            def run(self, cmd: str) -> State:
                return self._apply(cmd)

            def send(self, cmd: str) -> None:
                self._queue.append(self._apply(cmd))

            def send_step(self, frames: int, keys: int = 0) -> None:
                self.send(f'step {frames} {keys}')

            def receive(self) -> State:
                return self._queue.pop(0)

            def probe(self, hold: int, after: int, keys: tuple[int, ...], points: str):
                x, y, z = self.state.at
                cp = self.state.checkpoints
                out = []
                for k in keys:
                    if cp >= 1 and self.stall_s2:
                        out.append(Probe(k, self.state.frame + hold + 10, 1, cp, False, (x, y, z), 0.0))
                        continue
                    dx = 6.0 if k == UP else (0.5 if k == DOWN else 1.5)
                    nx = x + dx
                    ncp = 1 if (cp == 0 and nx >= 20.0) else cp
                    fin = cp >= 1 and nx >= 40.0
                    out.append(Probe(k, self.state.frame + hold + 10, 0, ncp, fin, (nx, y, z), 0.5))
                return out

            def close(self):
                pass

        road_pts = [(float(i), 2.0, 0.0) for i in range(41)]

        # Case A: Sector 1 improved by beam drive, Sector 2 has 'push' command -> preserved and total < best.
        with TemporaryDirectory() as tmp:
            cmds_a = ['s1_slow', 'steer 40 0 40,0,,push:10']
            ref_a = Refiner(lambda: TwoSectorSim(), cmds_a, Path(tmp), log=lambda _: None, hold=8, beam=2)
            ref_a.road = road_pts
            res_a = ref_a.drive_sectors(
                best=110, cp_frames=[60], cp_splits=[1], cp_positions=[(20.0, 2.0, 0.0)],
            )
            self.assertIsNotNone(res_a)
            out_a, frame_a = res_a
            self.assertLess(frame_a, 110)
            self.assertEqual(out_a[-1], 'steer 40 0 40,0,,push:10')

        # Case B: Sector 1 improves (from 60f down to ~16f), Sector 2 beam stalls -> incumbent fallback keeps gain!
        with TemporaryDirectory() as tmp:
            cmds_b = ['s1_slow', 's2_slow']
            ref_b = Refiner(
                lambda: TwoSectorSim(stall_s2=True), cmds_b, Path(tmp), log=lambda _: None, hold=8, beam=2,
            )
            ref_b.road = road_pts
            res_b = ref_b.drive_sectors(
                best=120, cp_frames=[60], cp_splits=[1], cp_positions=[(20.0, 2.0, 0.0)],
            )
            self.assertIsNotNone(res_b)
            out_b, frame_b = res_b
            self.assertLess(frame_b, 120)
            self.assertEqual(out_b[-1], 's2_slow')

    def test_refiner_eval_tails_pool_probe_skips_dead_replay_and_clamps_budget(self):
        from unittest.mock import Mock
        from ballance.autoplay.pool import PoolSim, SimPool, _Handle
        from ballance.autoplay.refine import Refiner

        def snap(frame, cp=0, deaths=0):
            return dict(
                frame=frame,
                gameplay=dict(deaths=deaths, checkpoints=cp, finished=False),
                ball=dict(name='Ball_Wood', position=[float(frame), 2.0, 0.0],
                          velocity=[0.5, 0.0, 0.0]),
            )

        pool = SimPool(None, 8)
        pool.close = Mock()
        probed_batches = []
        sequential_submits = []
        jobs = {}
        next_job = 10
        next_node = 2

        def fake_request(op, **args):
            nonlocal next_job, next_node
            if op == 'root':
                return dict(node=1, state=snap(100))
            if op == 'submit_batch':
                probed_batches.append(args['items'])
                out = []
                for idx, item in enumerate(args['items']):
                    jid = next_job
                    next_job += 1
                    jobs[jid] = item['commands']
                    out.append(dict(job=jid, worker=idx % 8))
                return dict(jobs=out)
            if op == 'wait_any':
                res = []
                for jid in args['jobs']:
                    cmds = jobs.pop(jid)
                    # Mask 4 dies without reaching cp; mask 1 reaches cp=1 cleanly; mask 2 hits budget miss.
                    total = sum(int(c.split()[1]) for c in cmds)
                    last_mask = int(cmds[-1].split()[2])
                    if last_mask == 4:
                        st = snap(100 + total, cp=0, deaths=1)
                    elif last_mask == 1:
                        st = snap(100 + total, cp=1, deaths=0)
                    else:
                        st = snap(100 + total, cp=0, deaths=0)
                    res.append(dict(job=jid, ok=True, state=st))
                return dict(results=res)
            if op == 'submit':
                sequential_submits.append(args['commands'])
                jid = next_job
                next_job += 1
                jobs[jid] = args['commands']
                return dict(job=jid, worker=0)
            if op == 'wait':
                cmds = jobs.pop(args['job'])
                next_node += 1
                total = sum(int(c.split()[1]) for c in cmds)
                return dict(ok=True, node=next_node, state=snap(100 + total, cp=1, deaths=0))
            if op in ('release', 'release_batch', 'cancel'):
                return {}
            raise AssertionError(op)

        pool.request = Mock(side_effect=fake_request)
        root_sim = PoolSim(pool, snap(100), _Handle(1))
        with TemporaryDirectory() as tmp:
            ref = Refiner(lambda: root_sim, [], Path(tmp), log=lambda _: None)
            # frame_limit=120 from start_frame=100 -> max_f=19!
            tails = [
                ['step 8 4'],               # dead non-reaching -> skipped with ZERO sequential replay
                ['step 15 2', 'step 15 1'], # exceeds max_f=19 -> clamped to ['step 15 2', 'step 4 1']
                ['step 10 1'],              # clean single-cmd winner at frame 110
            ]
            results, win_idx, win_sim, win_used = ref._eval_tails(
                root_sim, tails, target_cp=1, frame_limit=120, keep_best_sim=True,
            )
            self.assertEqual(len(probed_batches), 1)
            self.assertTrue(all(it['action'] == 'probe' for it in probed_batches[0]))
            # Verify clamped budget: tail 1 total probe frames <= 19 (frame_limit - 1 - 100).
            self.assertEqual(probed_batches[0][1]['commands'], ['step 15 2', 'step 4 1'])
            # Dead non-reaching tail[0] never triggers sequential advance replay; only exact replay
            # for tail[1] (which reached cp on clipped cmd? 100+4 -> wait) or fork check runs.
            self.assertNotIn(['step 8 4'], sequential_submits)
            self.assertEqual(win_idx, 2)
            self.assertEqual(results[0], None)
            self.assertEqual(results[2], 110)
            self.assertEqual(win_used, 1)
            self.assertIsNotNone(win_sim)
            win_sim.close()
        root_sim.close()
        pool.close.assert_called_once()

    def test_refiner_polish_leg_speculative_multiboundary_deterministic(self):
        from unittest.mock import Mock
        from ballance.autoplay.pool import PoolSim, SimPool, _Handle
        from ballance.autoplay.refine import Refiner
        from ballance.runtime.control import DOWN, LEFT, RIGHT, UP

        # Deterministic step physics: finishing requires reaching x >= 24.0 while keeping |z| <= 2.0.
        # UP advances x by +1.0/f; LEFT shifts z by +0.2/f (and RIGHT by -0.2/f).
        # Starting commands waste frames shifting +z then -z and using slow DOWN:
        # Polish at scales=(4, 2, 1) removes wasted steering/slow steps identically for workers=4 vs workers=12!
        def sim_run_cmds(start_st, cmds):
            f, (x, y, z) = start_st.frame, start_st.at
            d, fin = start_st.deaths, start_st.finished
            for cmd in cmds:
                parts = cmd.split()
                if parts[0] != 'step':
                    continue
                cnt, mask = int(parts[1]), int(parts[2])
                for _ in range(cnt):
                    f += 1
                    if d > 0 or fin:
                        continue
                    if mask & UP:
                        x += 1.0
                    elif mask & DOWN:
                        x += 0.25
                    else:
                        x += 0.5
                    if mask & LEFT:
                        z += 0.25
                    if mask & RIGHT:
                        z -= 0.25
                    if abs(z) > 2.5:
                        d += 1
                    elif x >= 24.0:
                        fin = True
                        break
            return dict(
                frame=f,
                gameplay=dict(deaths=d, checkpoints=0, finished=fin),
                ball=dict(name='Ball_Wood', position=[x, y, z], velocity=[0.5, 0.0, 0.0]),
            )

        def run_with_workers(workers):
            pool = SimPool(None, workers)
            pool.close = Mock()
            snap0 = dict(
                frame=0,
                gameplay=dict(deaths=0, checkpoints=0, finished=False),
                ball=dict(name='Ball_Wood', position=[0.0, 2.0, 0.0], velocity=[0.0, 0.0, 0.0]),
            )
            node_states = {1: _state(snap0)}
            jobs = {}
            next_job = 10
            next_node = 2
            batch_sizes = []

            def fake_request(op, **args):
                nonlocal next_job, next_node
                if op == 'root':
                    return dict(node=1, state=snap0)
                if op == 'submit_batch':
                    batch_sizes.append(len(args['items']))
                    out = []
                    for idx, item in enumerate(args['items']):
                        jid = next_job
                        next_job += 1
                        jobs[jid] = item
                        out.append(dict(job=jid, worker=idx % workers))
                    return dict(jobs=out)
                if op == 'wait_any':
                    res = []
                    for jid in args['jobs']:
                        item = jobs.pop(jid)
                        st = sim_run_cmds(node_states[item['node']], item['commands'])
                        if item['action'] == 'probe':
                            res.append(dict(job=jid, ok=True, state=st))
                        else:
                            next_node += 1
                            node_states[next_node] = _state(st)
                            res.append(dict(job=jid, ok=True, node=next_node, state=st))
                    return dict(results=res)
                if op == 'submit':
                    jid = next_job
                    next_job += 1
                    jobs[jid] = dict(node=args['node'], commands=args['commands'])
                    return dict(job=jid, worker=0)
                if op == 'wait':
                    item = jobs.pop(args['job'])
                    next_node += 1
                    st = sim_run_cmds(node_states[item['node']], item['commands'])
                    node_states[next_node] = _state(st)
                    return dict(ok=True, node=next_node, state=st)
                if op in ('release', 'release_batch', 'cancel'):
                    return {}
                raise AssertionError(op)

            pool.request = Mock(side_effect=fake_request)
            start_sim = PoolSim(pool, snap0, _Handle(1))
            base_cmds = [
                f'step 4 {LEFT}',
                f'step 4 {RIGHT}',
                f'step 8 {DOWN}',
                f'step 10 {UP}',
                f'step 8 {UP}',
                f'step 12 {UP}',
            ]
            # Verify baseline frame first:
            base_end = sim_run_cmds(_state(snap0), base_cmds)
            self.assertTrue(base_end['gameplay']['finished'])
            base_frame = base_end['frame']
            with TemporaryDirectory() as tmp:
                ref = Refiner(lambda: start_sim, [], Path(tmp), log=lambda _: None)
                res = ref._polish_leg(start_sim, base_cmds, base_frame, scales=(4, 2, 1))
            start_sim.close()
            pool.close.assert_called_once()
            return res, base_frame, batch_sizes

        res_4, base_f, _ = run_with_workers(4)
        res_12, _, batches_12 = run_with_workers(12)
        self.assertIsNotNone(res_4)
        self.assertIsNotNone(res_12)
        _, cmds_4, frame_4 = res_4
        _, cmds_12, frame_12 = res_12
        self.assertLess(frame_4, base_f)
        self.assertEqual((cmds_4, frame_4), (cmds_12, frame_12))
        # Speculative multi-boundary batching sends bigger batches on workers=12 (> 8).
        self.assertTrue(any(sz > 6 for sz in batches_12))

    def test_refiner_reuses_guide_spans_without_retracing_guide_commands(self):
        from ballance.autoplay.refine import Refiner

        with TemporaryDirectory() as tmp:
            work = Path(tmp)

            class TraceSim:
                def __init__(self, trace: Path, steer_mode: bool):
                    self.trace = trace
                    self.steer_mode = steer_mode
                    self.state = State(0, 0, 0, False, 'Wood', (0.0, 2.0, 0.0), (0.0, 0.0, 0.0), {}, None)
                    self._rows: list[tuple[int, float, float, float]] = [(0, 0.0, 2.0, 0.0)]

                def run(self, cmd: str) -> State:
                    f, (x, y, z) = self.state.frame, self.state.at
                    if self.steer_mode:
                        for s in range(1, 11):
                            self._rows.append((f + s, x + 2.0 * s, y, 0.0))
                        f += 10
                        x += 20.0
                    else:
                        for s in range(1, 6):
                            self._rows.append((f + s, x + 4.0 * s, y, 0.0))
                        f += 5
                        x += 20.0
                    fin = x >= 60.0
                    self.state = State(f, 0, 0, fin, 'Wood', (x, y, z), (0.5, 0.0, 0.0), {}, None)
                    return self.state

                def close(self):
                    lines = ['frame,id,name,' + ','.join(f'm{i}' for i in range(16))]
                    for fr, x, y, z in self._rows:
                        lines.append(f'{fr},1,Ball_Wood,1,0,0,0,0,1,0,0,0,0,1,0,{x},{y},{z},1')
                    self.trace.write_text('\n'.join(lines) + '\n', encoding='utf-8')

            guide_cmds = [
                'steer 10 0 20,0',
                'steer 10 0 40,0',
                'steer 10 0 60,0',
            ]
            ref0 = Refiner(lambda trace=None: TraceSim(trace, True), guide_cmds, work, log=lambda _: None)
            best0, _, _, _, _ = ref0._trace_route()
            self.assertEqual(best0, 30)
            self.assertEqual(len(ref0.steer_guides), 3)
            self.assertEqual(len(ref0.guide_spans), 3)

            traces_started = []

            def start_pass1(trace=None):
                traces_started.append(trace.name if trace is not None else None)
                return TraceSim(trace, False)

            step_cmds = ['step 5 1', 'step 5 1', 'step 5 1']
            ref1 = Refiner(
                start_pass1, step_cmds, work, log=lambda _: None,
                guide_commands=guide_cmds, guide_spans=ref0.guide_spans,
            )
            best1, _, _, _, _ = ref1._trace_route()
            self.assertEqual(best1, 15)
            # Only refine.csv was traced; refine_guide.csv was never started!
            self.assertEqual(traces_started, ['refine.csv'])
            self.assertEqual(len(ref1.steer_guides), 3)
            self.assertLess(ref1.steer_guides[-1][1], float(len(ref1.road)))

    def test_try_mechanisms_skips_unreachable_unknown_mechanism_with_zero_tries(self):
        from collections import deque
        from ballance.autoplay.seek import Node

        # Two disconnected islands separated by >60 units of empty void (CELL=1.0).
        terrain = ground((0, 8, 0, 4, 0.0), (70, 78, 0, 4, 0.0))
        ways = Ways(terrain)
        start_state = State(0, 0, 0, False, 'Stone', (2.5, 2.0, 2.0), (0.0, 0.0, 0.0), {}, None)
        far_pusher = SlidePusher(Pusher('P_Modul_01_99:P_Modul_01_Pusher', (1.0, 0.0)), 99, (76.5, 1.1, 2.0), run_back=3.0)
        near_pusher = SlidePusher(Pusher('P_Modul_01_01:P_Modul_01_Pusher', (1.0, 0.0)), 1, (7.0, 1.1, 2.0), run_back=2.0)

        class DummySim:
            def __init__(self, st):
                self.state = st
                self.closed = False

            def fork(self):
                return DummySim(self.state)

            def close(self):
                self.closed = True

        solver = Solver.__new__(Solver)
        solver.goals = ['PC_TwoFlames_01']
        solver.ground = SimpleNamespace(marks={'PC_TwoFlames_01': (15.0, 0.0, 3.0)})
        solver.log = lambda _: None
        solver.ways = lambda there: ways
        seeker_calls = []

        def spy_seeker(sector, there, entry, n, *, retry=False, guide=None, objective=None):
            seeker_calls.append(objective)
            raise AssertionError('unreachable mechanism should never construct a Seeker')

        solver._seeker = spy_seeker
        sim = DummySim(start_state)
        attempt = solver._try_mechanisms(
            1, start_state, sim, tries=2000, at_checkpoint=False,
            prepared=(deque([far_pusher]), [], []),
        )
        self.assertIsNone(attempt)
        self.assertEqual(seeker_calls, [])

        # Queue unreachable far_pusher BEFORE reachable near_pusher: far_pusher is deferred/skipped
        # with ZERO Seeker calls, near_pusher clears, and final search receives cleared state.
        seeker_calls.clear()

        class ClearSim(DummySim):
            def __init__(self, st, tag='root'):
                super().__init__(st)
                self.tag = tag

            def fork(self):
                return ClearSim(self.state, self.tag)

        class FakeSeeker:
            def __init__(self, entry, objective):
                self.root_sim = entry
                self.objective = objective
                self.tries = 5
                self.nodes = {}

            def seek(self, cap):
                nxt_st = State(
                    self.root_sim.state.frame + 20, 0, 1 if self.objective is None else 0,
                    False, 'Stone', (7.5, 2.0, 2.0), (0.2, 0.0, 0.0), {}, None,
                )
                nxt_sim = ClearSim(nxt_st, tag='cleared' if self.objective is not None else 'won')
                return Node(None, 'ok', ('steer 20 0 7.5,2',), nxt_st, ('ok',), 0.0, nxt_sim, done=True)

            def close(self, keep=None, keep_set=()):
                pass

        solver._mechanism_search = lambda obj, there, st: SimpleNamespace(
            part=obj.part if isinstance(obj, ReachFloor) else obj.pusher.part,
            kind='return' if isinstance(obj, ReachFloor) else 'pusher',
            ways=ways, actions=[obj], limit=100, flight_doubt=0.0,
        )

        def fake_seeker2(sector, there, entry, n, *, retry=False, guide=None, objective=None):
            seeker_calls.append((objective, getattr(entry, 'tag', 'root')))
            return FakeSeeker(entry, objective)

        solver._seeker = fake_seeker2
        sim2 = ClearSim(start_state, tag='root')
        attempt2 = solver._try_mechanisms(
            1, start_state, sim2, tries=2000, at_checkpoint=False,
            prepared=(deque([far_pusher, near_pusher]), [], []),
        )
        self.assertIsNotNone(attempt2)
        # Seeker never called for far_pusher; near_pusher + its exit ReachFloor + final search ran.
        self.assertTrue(all(obj is not far_pusher for obj, _ in seeker_calls))
        self.assertEqual(seeker_calls[0][0], near_pusher)
        self.assertEqual(seeker_calls[0][1], 'root')
        self.assertIsNone(seeker_calls[-1][0])
        self.assertEqual(seeker_calls[-1][1], 'cleared')
        attempt2.close()

    def test_drive_sectors_falls_back_to_coarser_hold_and_bridged_incumbent_on_stall(self):
        from ballance.autoplay.refine import Refiner
        from ballance.runtime.control import Probe, UP

        class FallbackSectorSim:
            def __init__(
                self, frame=0, x=0.0, z=0.0, cp=0, deaths=0, finished=False, *,
                require_hold8: bool = False,
            ):
                self.state = State(frame, deaths, cp, finished, 'Wood', (x, 2.0, z), (0.3, 0.0, 0.0), {}, None)
                self.require_hold8 = require_hold8
                self._queue: list[State] = []

            def rebase(self):
                pass

            def fork(self):
                return FallbackSectorSim(
                    self.state.frame, self.state.at[0], self.state.at[2],
                    self.state.checkpoints, self.state.deaths, self.state.finished,
                    require_hold8=self.require_hold8,
                )

            def _apply(self, cmd: str) -> State:
                f, (x, y, z) = self.state.frame, self.state.at
                cp, d, fin = self.state.checkpoints, self.state.deaths, self.state.finished
                if cmd == 's1_slow':
                    f, x, z, cp = f + 80, 20.0, 0.0, 1
                elif cmd == 'steer 160 0 20.00,0.00':
                    # Bridge smoothly realigns z from shifted exit z=1.0 back onto centerline z=0.0!
                    f, x, z = f + 6, 20.0, 0.0
                elif cmd == 's2_need_center':
                    if abs(z) > 0.2:
                        f, d = f + 10, d + 1
                    else:
                        f, x, fin = f + 50, 40.0, True
                elif cmd.startswith('step '):
                    _, cnt_s, mask_s = cmd.split()
                    cnt, mask = int(cnt_s), int(mask_s)
                    if cp >= 1:
                        if self.require_hold8 and cnt == 8 and mask == UP:
                            x += 4.0
                            f += cnt
                            if x >= 40.0:
                                fin = True
                        else:
                            # hold=4 (or Case B) stalls on sector 2!
                            f += cnt
                            d += 1
                    else:
                        dx = 5.0 if mask == UP else 0.2
                        x += dx
                        z = 1.0  # Faster beam exit leaves ball offset z=1.0 vs baseline z=0.0
                        f += cnt
                        if x >= 20.0:
                            cp = 1
                self.state = State(f, d, cp, fin, 'Wood', (x, y, z), (0.5, 0.0, 0.0), {}, None)
                return self.state

            def run(self, cmd: str) -> State:
                return self._apply(cmd)

            def send(self, cmd: str) -> None:
                self._queue.append(self._apply(cmd))

            def send_step(self, frames: int, keys: int = 0) -> None:
                self.send(f'step {frames} {keys}')

            def receive(self) -> State:
                return self._queue.pop(0)

            def probe(self, hold: int, after: int, keys: tuple[int, ...], points: str):
                x, y, z = self.state.at
                cp = self.state.checkpoints
                out = []
                for k in keys:
                    if cp >= 1 and not (self.require_hold8 and hold == 8 and k == UP):
                        out.append(Probe(k, self.state.frame + hold + 10, 1, cp, False, (x, y, z), 0.0))
                        continue
                    dx = 5.0 if k == UP else 0.5
                    nx = x + dx
                    ncp = 1 if (cp == 0 and nx >= 20.0) else cp
                    fin = cp >= 1 and nx >= 40.0
                    out.append(Probe(k, self.state.frame + hold + 10, 0, ncp, fin, (nx, y, z), 0.5))
                return out

            def close(self):
                pass

        road_pts = [(float(i), 2.0, 0.0) for i in range(41)]

        # Case A: Sector 2 dies on hold=4/6 but succeeds on coarser fallback hold=8.
        with TemporaryDirectory() as tmp:
            ref_a = Refiner(
                lambda: FallbackSectorSim(require_hold8=True),
                ['s1_slow', 's2_need_center'], Path(tmp), log=lambda _: None, hold=4, beam=2,
            )
            ref_a.road = road_pts
            res_a = ref_a.drive_sectors(
                best=130, cp_frames=[80], cp_splits=[1], cp_positions=[(20.0, 2.0, 0.0)],
            )
            self.assertIsNotNone(res_a)
            cmds_a, frame_a = res_a
            self.assertLess(frame_a, 130)
            self.assertIn(f'step 8 {UP}', cmds_a)

        # Case B: Sector 2 dies on hold=8 (no valid hold), and raw incumbent replay dies at z=1.0,
        # so bridged incumbent replay rescues sector 2 and preserves sector 1's frame savings.
        with TemporaryDirectory() as tmp:
            ref_b = Refiner(
                lambda: FallbackSectorSim(require_hold8=False),
                ['s1_slow', 's2_need_center'], Path(tmp), log=lambda _: None, hold=8, beam=2,
            )
            ref_b.road = road_pts
            res_b = ref_b.drive_sectors(
                best=130, cp_frames=[80], cp_splits=[1], cp_positions=[(20.0, 2.0, 0.0)],
            )
            self.assertIsNotNone(res_b)
            cmds_b, frame_b = res_b
            self.assertLess(frame_b, 130)
            self.assertEqual(cmds_b[-2:], ['steer 160 0 20.00,0.00', 's2_need_center'])

    def test_press_switch_weighted_chute_retreats_and_rejects_chute_drop(self):
        from ballance.autoplay.modules import BridgeSwitch
        from ballance.autoplay.seek import PressSwitch

        sw = BridgeSwitch('P_Modul_37_01:Bridge', (-501.5, -24.7, 196.8), (0.0, 1.0))
        press = PressSwitch(sw, body=10, weight=(20, (-501.5, -15.4, 163.1)))
        opened_turns = {10: (0.0, 0.0, -1.0, 0.0, 1.0, 0.0, 1.0, 0.0, 0.0)}

        # Actions must retreat and include the -1.0 tap so the ball doesn't plunge down the chute.
        near_stone = State(
            100, 0, 0, False, 'Wood', (-501.5, -15.4, 155.0), (0.0, 0.0, 0.0),
            {10: ('Bridge', (-501.5, -24.7, 196.8)), 20: ('P_Ball_Stone_01', (-501.5, -15.4, 163.1))},
            None, opened_turns,
        )
        actions = press.actions(near_stone)
        self.assertEqual(len(actions), 3)
        self.assertTrue(all(len(cmds) == 4 for _, cmds in actions))
        self.assertIn('162.1', actions[0][1][1])  # 163.1 - 1.0 tap target

        # Reject: bridge open, but loose stone never moved.
        unmoved_stone = State(
            200, 0, 0, False, 'Wood', (-501.5, -15.4, 155.0), (0.0, 0.0, 0.0),
            {10: ('Bridge', (-501.5, -24.7, 196.8)), 20: ('P_Ball_Stone_01', (-501.5, -15.4, 163.5))},
            None, opened_turns,
        )
        self.assertFalse(press.reached(unmoved_stone))

        # Reject: stone moved, but player slid down the chute behind it.
        slid_down = State(
            200, 0, 0, False, 'Wood', (-501.4, -22.6, 187.6), (0.0, 0.0, 0.0),
            {10: ('Bridge', (-501.5, -24.7, 196.8)), 20: ('P_Ball_Stone_01', (-501.5, -24.7, 196.8))},
            None, opened_turns,
        )
        self.assertFalse(press.reached(slid_down))

        # Accept: bridge open, stone rolled onto pedal, player retreated safely on upper ledge.
        safe_upper = State(
            200, 0, 0, False, 'Wood', (-501.5, -15.4, 155.1), (0.0, 0.0, 0.0),
            {10: ('Bridge', (-501.5, -24.7, 196.8)), 20: ('P_Ball_Stone_01', (-501.5, -24.7, 196.8))},
            None, opened_turns,
        )
        self.assertTrue(press.reached(safe_upper))

    def test_got_nowhere_detects_trapped_pocket_and_allows_escaped_search(self):
        from ballance.autoplay.seek import Node

        root_st = State(0, 0, 0, False, 'Wood', (0.0, 0.0, 0.0), (0.0, 0.0, 0.0), {}, None)
        root = Node(None, 'start', (), root_st, ('r',), 100.0, None)
        root.came = {'lost': 400, 'stayed': 150}
        near_st = State(50, 0, 0, False, 'Wood', (5.0, 0.0, 0.0), (0.0, 0.0, 0.0), {}, None)
        near = Node(root, 'n1', (), near_st, ('n1',), 80.0, None)
        near.came = {'lost': 100, 'new': 1}
        trapped = SimpleNamespace(root=root, nodes={'r': root, 'n1': near})
        self.assertTrue(Solver._got_nowhere(trapped))

        far_st = State(50, 0, 0, False, 'Wood', (25.0, 0.0, 0.0), (0.0, 0.0, 0.0), {}, None)
        far = Node(root, 'n2', (), far_st, ('n2',), 80.0, None)
        escaped = SimpleNamespace(root=root, nodes={'r': root, 'n2': far})
        self.assertFalse(Solver._got_nowhere(escaped))

    def test_checkpoint_entry_lost_and_root_doomed_guard(self):
        from ballance.autoplay.seek import Node

        terrain = ground((0, 12, 0, 12, 0.0))
        solver = Solver.__new__(Solver)
        solver.ground = terrain
        before = State(100, 0, 1, False, 'Stone', (5.5, 2.0, 5.5), (0.4, 0.0, 0.0), {}, None)
        ok_after = State(200, 0, 1, False, 'Stone', (7.5, 2.0, 5.5), (0.1, 0.0, 0.0), {}, None)
        fallen_after = State(200, 0, 1, False, 'Stone', (20.0, -30.0, 5.5), (0.1, -0.5, 0.0), {}, None)
        self.assertFalse(solver._checkpoint_entry_lost(before, ok_after))
        self.assertTrue(solver._checkpoint_entry_lost(before, fallen_after))

        # _root_doomed aborts only when 1 node has 8+ rounds and >=64 tries with 100% deaths.
        root = Node(None, 'start', (), fallen_after, ('start',), 100.0, None)
        root.rounds = 8
        root.came = {'lost': 70}
        sk = Seeker.__new__(Seeker)
        sk.racing = False
        sk.root = root
        sk.nodes = {'start': root}
        sk.tries = 70
        self.assertTrue(sk._root_doomed())
        root.came = {'lost': 69, 'stayed': 1}
        self.assertFalse(sk._root_doomed())

    def test_restless_detects_rotating_and_stirring_ignores_distant_parts(self):
        # 1) _restless detects a body rotating in place during idle frames.
        class RotStubSim:
            def __init__(self, step_idx=0):
                self.step_idx = step_idx
                self.state = self._make(0)

            @staticmethod
            def _make(idx):
                ang = 0.05 * idx
                c, s = math.cos(ang), math.sin(ang)
                return State(
                    idx * 30, 0, 0, False, 'Wood', (0.0, 2.0, 0.0), (0.0, 0.0, 0.0),
                    {7: ('P_Modul_41', (10.0, 0.0, 0.0))}, None,
                    {7: (c, -s, 0.0, s, c, 0.0, 0.0, 0.0, 1.0)},
                )

            def fork(self):
                return RotStubSim(self.step_idx)

            def step(self, frames, keys=0):
                self.step_idx += 1
                self.state = self._make(self.step_idx)
                return self.state

            def close(self):
                pass

        sk = Seeker.__new__(Seeker)
        sk.root_sim = RotStubSim()
        sk.began = dict(sk.root_sim.state.bodies)
        sk.began_turns = dict(sk.root_sim.state.turns)
        self.assertIn(7, sk._restless())

        # 2) _stirring ignores bodies > 120 units away, still detects nearby stirring parts.
        sk.restless = set()
        sk.parts = {7: SimpleNamespace(name='P_Modul_41_01:P_Modul_41')}
        b_far = State(
            0, 0, 0, False, 'Wood', (0.0, 2.0, 0.0), (0.0, 0.0, 0.0),
            {7: ('P_Modul_41', (500.0, 0.0, 0.0))}, None,
        )
        a_far = State(
            30, 0, 0, False, 'Wood', (0.0, 2.0, 0.0), (0.0, 0.0, 0.0),
            {7: ('P_Modul_41', (501.0, 0.0, 0.0))}, None,
        )
        self.assertFalse(sk._stirring(b_far, a_far))
        b_near = State(
            0, 0, 0, False, 'Wood', (0.0, 2.0, 0.0), (0.0, 0.0, 0.0),
            {7: ('P_Modul_41', (10.0, 0.0, 0.0))}, None,
        )
        a_near = State(
            30, 0, 0, False, 'Wood', (0.0, 2.0, 0.0), (0.0, 0.0, 0.0),
            {7: ('P_Modul_41', (11.0, 0.0, 0.0))}, None,
        )
        self.assertTrue(sk._stirring(b_near, a_near))

    def test_pareto_frontier_drops_same_pad_duplicates_and_keeps_distinct_ball_or_speed(self):
        from ballance.autoplay.solve import _SectorCandidate, _select_sector_frontier

        class StubSim:
            def __init__(self, frame, ball, x, vx):
                self.state = State(frame, 0, 1, False, ball, (x, 2.0, 0.0), (vx, 0.0, 0.0), {}, None)
                self.closed = False

            def close(self):
                self.closed = True

        # Same checkpoint pad (x=10 vs x=12), 2 frames apart, 0.02 speed diff -> dominated duplicate!
        s_best = StubSim(100, 'Stone', 10.0, 0.41)
        s_dup = StubSim(102, 'Stone', 12.0, 0.43)
        s_fast = StubSim(108, 'Stone', 11.0, 0.52)  # +0.11 speed gain -> Pareto non-dominated
        s_wood = StubSim(112, 'Wood', 10.5, 0.30)   # distinct ball -> always kept
        kept = _select_sector_frontier(
            [_SectorCandidate([], s, s.state.frame, False, s.state) for s in (s_best, s_dup, s_fast, s_wood)],
            width=3,
            next_dir=(1.0, 0.0),
        )
        self.assertEqual([c.frame for c in kept], [100, 112, 108])
        self.assertTrue(s_dup.closed)
        for c in kept:
            c.close()

    def test_optimization_parity_room_guide_settle_ways_base_and_shorten_modes(self):
        from ballance.autoplay import guide as gmod
        from ballance.autoplay import space as spmod

        # 1) Vectorized space.room() matches per-triangle reference.
        tris = np.array([
            [[0.0, 0.0, 0.0], [4.0, 0.0, 0.0], [0.0, 0.0, 4.0]],
            [[4.0, 0.0, 4.0], [4.0, 0.0, 0.0], [0.0, 0.0, 4.0]],
            [[1.0, 3.0, 1.0], [3.0, 3.5, 1.0], [1.0, 3.0, 3.0]],
        ], dtype=np.float64)
        got_room = spmod.room(tris)
        self.assertIn((1, 1), got_room)
        u, t = got_room[(1, 1)]
        self.assertLess(u, t)

        # 2) Build a >256-node terrain so scipy Dijkstra + _build_roll_edges + base_ways all execute.
        terrain = ground((0, 24, 0, 16, 0.0), (26, 36, 0, 16, -2.0))
        ways_fast = Ways(terrain)
        # Reference path via non-empty tangents forces neighbours()+_step() fallback.
        t_tan = Terrain(terrain.layers, terrain.rails, {(-999, -999): (1.0, 0.0)}, set(), terrain.marks, terrain.spans)
        ways_ref = Ways(t_tan)
        self.assertEqual(ways_fast.width, ways_ref.width)
        self.assertEqual(ways_fast.rim, ways_ref.rim)
        self.assertEqual(ways_fast.flights, ways_ref.flights)

        # 3) base_ways flight reuse parity after modifying a local cell.
        layers2 = {c: list(hs) for c, hs in terrain.layers.items()}
        layers2[(5, 5)] = [0.5]
        t2 = Terrain(layers2, terrain.rails, {}, set(), terrain.marks, terrain.spans)
        w_base_inc = Ways(t2, base_ways=ways_fast)
        w_base_scr = Ways(t2)
        self.assertEqual(w_base_inc.rim, w_base_scr.rim)
        self.assertEqual(set(w_base_inc.flights), set(w_base_scr.flights))

        # 4) Guide._settle scipy vs pure-Python parity (including places, extra, unknown) + first_hard.
        g_scipy = Guide(ways_fast, (33.5, -2.0, 7.5))
        g_scipy.places[(g_scipy.spot((10, 7, 0)), 'Wood')] = (1, 3)
        g_scipy.extra[((12, 7, 0), (13, 7, 0), 'Wood')] = 25.0
        g_scipy.start_from((2.5, 2.0, 7.5), 'Wood')

        orig_scipy = gmod._HAS_SCIPY
        try:
            gmod._HAS_SCIPY = False
            g_py = Guide(ways_fast, (33.5, -2.0, 7.5))
            g_py.places[(g_py.spot((10, 7, 0)), 'Wood')] = (1, 3)
            g_py.extra[((12, 7, 0), (13, 7, 0), 'Wood')] = 25.0
            g_py.start_from((2.5, 2.0, 7.5), 'Wood')
        finally:
            gmod._HAS_SCIPY = orig_scipy

        self.assertAlmostEqual(
            g_scipy.remaining((2.5, 2.0, 7.5), 'Wood'),
            g_py.remaining((2.5, 2.0, 7.5), 'Wood'),
            places=6,
        )
        fd, fk = g_scipy.first_hard((2.5, 2.0, 7.5), 'Wood', 32.0)
        for cut in (4.0, 8.0, 16.0, 28.0):
            expected_kind = fk if fd < cut else ('roll', 'open')
            self.assertEqual(expected_kind, g_scipy.ahead_kind((2.5, 2.0, 7.5), 'Wood', cut))

        # 5) Seeker._shorten_guided_modes matches Seeker.guided bit-for-bit, and safe_single clear parity.
        st = State(0, 0, 0, False, 'Wood', (2.5, 2.0, 7.5), (0.2, 0.0, 0.0), {}, None)
        sk = Seeker.__new__(Seeker)
        sk.guide = g_scipy
        steps_ext = g_scipy.steps(st.at, st.ball, 50.0)
        full_way = [g_scipy.place(steps_ext[0][0])]
        full_cum = [0.0]
        for s in steps_ext:
            pt = g_scipy.place(s[1])
            full_cum.append(full_cum[-1] + math.dist(full_way[-1], pt))
            full_way.append(pt)
        full_conds = [g_scipy.condition(s) for s in steps_ext]
        for cells in (6.0, 14.0, 26.0):
            fast_modes = dict(sk._shorten_guided_modes(st, cells, full_way, full_conds, full_cum))
            for rush, tight, pace, tag in (
                (False, False, 1.0, 'go'),
                (True, False, 1.0, 'rush'),
                (True, True, 1.0, 'cut'),
                (False, False, 1.55, 'pace'),
            ):
                ref = sk.guided(st, cells, rush=rush, tight=tight, pace=pace)
                self.assertEqual(fast_modes[tag], ref[0])

    def test_rope_bridge_flex_distant_restless_and_isolated_lift_recovery(self):
        # 1) P_Modul_29_Platte flexing 1-2 units is ignored in moved() and _stirring(),
        #    while a broken slat dropping > 4.5 units is recorded as (body, None).
        sk = Seeker.__new__(Seeker)
        sk.base = SimpleNamespace(ways=SimpleNamespace(omitted=set()))
        sk.parts = {
            1: SimpleNamespace(name='P_Modul_29_01:P_Modul_29_Platte07'),
            2: SimpleNamespace(name='P_Box_01:P_Box_MF'),
        }
        sk.began = {
            1: ('P_Modul_29_Platte07', (10.0, 0.0, 10.0)),
            2: ('P_Box_MF', (200.0, 0.0, 10.0)),
        }
        sk.began_turns = {}
        sk.restless = set()
        sk.late = set()
        sk.switches = {}
        sk.pushers = {}
        sk.wandered = {}
        flex = State(0, 0, 0, False, 'Wood', (10.0, 2.0, 10.0), (0.0, 0.0, 0.0),
                     {1: ('P_Modul_29_Platte07', (10.0, -1.5, 10.0)),
                      2: ('P_Box_MF', (200.0, 0.0, 10.0))}, None)
        self.assertEqual(sk.moved(flex), frozenset())
        prev = State(0, 0, 0, False, 'Wood', (10.0, 2.0, 10.0), (0.0, 0.0, 0.0),
                     {1: ('P_Modul_29_Platte07', (10.0, 0.0, 10.0)),
                      2: ('P_Box_MF', (200.0, 0.0, 10.0))}, None)
        self.assertFalse(sk._stirring(prev, flex))
        broken = State(0, 0, 0, False, 'Stone', (10.0, 2.0, 10.0), (0.0, 0.0, 0.0),
                       {1: ('P_Modul_29_Platte07', (10.0, -6.0, 10.0)),
                        2: ('P_Box_MF', (200.0, 0.0, 10.0))}, None)
        self.assertEqual(sk.moved(broken), frozenset({(1, None)}))

        # 2) Distant wandering body (>120 units away) is immediately marked restless by _by_itself,
        #    and lies() filters active restless poses while preserving fallen (body, None).
        pnode = SimpleNamespace(state=prev, key=(0, 0, 0, 'Wood', frozenset()))
        cnode = SimpleNamespace(state=prev, key=(0, 0, 0, 'Wood', frozenset({(2, (101, 0, 5))})))
        sk._by_itself(pnode, cnode)
        self.assertIn(2, sk.restless)
        self.assertEqual(sk.lies(frozenset({(2, (101, 0, 5))})), frozenset())
        self.assertEqual(sk.lies(frozenset({(2, None)})), frozenset({(2, None)}))

        # 3) Guide._join() bridges from fresh/isolated nodes even when near_rim is empty.
        terrain = ground((0, 6, 0, 6, 0.0), (12, 18, 0, 6, 16.0))
        base_ways = Ways(terrain)
        # Move a flat 3x3 slab to (0..3, y=16.0, 0..3) — isolated above lower floor, not in base_ways.rim.
        slab = np.array([
            [[0.0, 16.0, 0.0], [3.0, 16.0, 0.0], [0.0, 16.0, 3.0]],
            [[3.0, 16.0, 3.0], [3.0, 16.0, 0.0], [0.0, 16.0, 3.0]],
        ], dtype=np.float64)
        moved_ways = base_ways.with_parts(set(), [('P_Modul_03_01:P_Modul_03_Floor', slab)])
        self.assertTrue(moved_ways.fresh)
        self.assertFalse(moved_ways.fresh & moved_ways.rim)
        g = Guide(moved_ways, (15.5, 16.0, 3.5))
        g.start_from((1.5, 18.0, 1.5), 'Wood')
        self.assertLess(g.remaining((1.5, 18.0, 1.5), 'Wood'), NOWHERE)

    def test_lazy_state_and_guide_trace_and_regular_parity(self):
        from dataclasses import replace as dc_replace
        from ballance.runtime.control import read_state

        # 1) Lazy State bodies/turns descriptors preserve equality, replace(), and lazy decoding.
        doc = {
            'frame': 42,
            'gameplay': {'deaths': 0, 'checkpoints': 1, 'finished': False},
            'ball': {'name': 'Ball_Wood', 'position': [1.0, 2.0, 3.0], 'velocity': [0.1, 0.0, 0.2]},
            'bodies': [[7, 'P_Modul_25_Bridge', 10.0, 20.0, 30.0, 1, 0, 0, 0, 1, 0, 0, 0, 1]],
        }
        st = read_state(doc)
        self.assertIn('_raw_bodies', st.__dict__)
        self.assertNotIn('bodies', st.__dict__)
        self.assertNotIn('turns', st.__dict__)
        self.assertEqual(st.turns, {7: (1, 0, 0, 0, 1, 0, 0, 0, 1)})
        self.assertNotIn('bodies', st.__dict__)
        self.assertEqual(st.bodies, {7: ('P_Modul_25_Bridge', (10.0, 20.0, 30.0))})
        self.assertNotIn('_raw_bodies', st.__dict__)
        st_rep = dc_replace(read_state(doc), ball='Stone')
        self.assertEqual(st_rep.ball, 'Stone')
        self.assertEqual(st_rep.turns, {7: (1, 0, 0, 0, 1, 0, 0, 0, 1)})
        direct = State(
            42, 0, 1, False, 'Wood', (1.0, 2.0, 3.0), (0.1, 0.0, 0.2),
            {7: ('P_Modul_25_Bridge', (10.0, 20.0, 30.0))}, None,
            {7: (1, 0, 0, 0, 1, 0, 0, 0, 1)},
        )
        self.assertEqual(read_state(doc), direct)

        # 2) Ways.regular() sparse grade-rewrite matches full rewrite and Guide._trace matches uncached.
        slope_layers = {(i, j): [float(i) * 0.4] for i in range(20) for j in range(16)}
        slope_terrain = Terrain(slope_layers, set(), {}, set(), {}, {})
        w_full = Ways(slope_terrain)
        w_reg = w_full.regular()
        for node, edges in w_reg.back.items():
            for _, _, k in edges:
                self.assertNotEqual(w_reg.kinds[k][0], 'grade')
        g = Guide(w_full, (18.5, 18 * 0.4, 7.5))
        g.start_from((1.5, 1 * 0.4 + 2.0, 7.5), 'Wood')
        a_short = g.ahead((1.5, 1 * 0.4 + 2.0, 7.5), 'Wood', 6.0)
        s_mid = g.steps((1.5, 1 * 0.4 + 2.0, 7.5), 'Wood', 12.0)
        a_cached = g.ahead((1.5, 1 * 0.4 + 2.0, 7.5), 'Wood', 6.0)
        self.assertEqual(a_short, a_cached)
        self.assertEqual(len(g.steps((1.5, 1 * 0.4 + 2.0, 7.5), 'Wood', 12.0)), len(s_mid))

    def test_deferred_bodies_decode_and_settle_fallback(self):
        import json
        from ballance.autoplay import guide as gmod
        from ballance.autoplay.pool import _decode_reply_defer_bodies
        from ballance.runtime.control import non_ball_bodies_key, read_state

        # 1) Deferred JSON bodies slicing handles Ball_Wood at start/middle/end and fallback cases.
        raw_reply = {
            'id': 9,
            'ok': True,
            'results': [
                {
                    'job': 1,
                    'ok': True,
                    'node': 10,
                    'state': {
                        'frame': 100,
                        'gameplay': {'deaths': 0, 'checkpoints': 0, 'finished': False},
                        'ball': {'name': 'Ball_Wood', 'position': [1.0, 2.0, 3.0], 'velocity': [0, 0, 0]},
                        'bodies': [
                            [1, 'Ball_Wood', 1.0, 2.0, 3.0, 1, 0, 0, 0, 1, 0, 0, 0, 1],
                            [2, 'P_Box_01', 10.0, 0.0, 5.0, 1, 0, 0, 0, 1, 0, 0, 0, 1],
                        ],
                    },
                },
                {
                    'job': 2,
                    'ok': True,
                    'node': 11,
                    'state': {
                        'frame': 110,
                        'gameplay': {'deaths': 0, 'checkpoints': 0, 'finished': False},
                        'ball': {'name': 'Ball_Wood', 'position': [5.0, 2.0, 3.0], 'velocity': [0, 0, 0]},
                        'bodies': [
                            [1, 'Ball_Wood', 5.0, 2.0, 3.0, 1, 0, 0, 0, 1, 0, 0, 0, 1],
                            [2, 'P_Box_01', 10.0, 0.0, 5.0, 1, 0, 0, 0, 1, 0, 0, 0, 1],
                        ],
                    },
                },
            ],
        }
        line = json.dumps(raw_reply, separators=(',', ':'))
        decoded = _decode_reply_defer_bodies(line)
        self.assertIsInstance(decoded['results'][0]['state']['bodies'], str)
        s0 = read_state(decoded['results'][0]['state'])
        s1 = read_state(decoded['results'][1]['state'])
        # Same non-Ball bodies key even though Ball_Wood moved, without decoding JSON.
        self.assertEqual(non_ball_bodies_key(s0), non_ball_bodies_key(s1))
        self.assertNotIn('bodies', s0.__dict__)
        # Accessing .bodies decodes accurately and preserves _non_ball_raw.
        self.assertEqual(s0.bodies[2], ('P_Box_01', (10.0, 0.0, 5.0)))
        self.assertEqual(s0.turns[2], (1, 0, 0, 0, 1, 0, 0, 0, 1))
        self.assertEqual(non_ball_bodies_key(s0), non_ball_bodies_key(s1))

        # Escaped / unusual string containing ']]' falls back cleanly to standard json.loads.
        weird = json.dumps({
            'id': 10, 'ok': True,
            'state': {'bodies': [[1, 'Weird]]Name', 0, 0, 0]]},
        }, separators=(',', ':'))
        w_dec = _decode_reply_defer_bodies(weird)
        self.assertEqual(w_dec['state']['bodies'], [[1, 'Weird]]Name', 0, 0, 0]])

        # 2) Pure-Python Guide._settle() fallback handles hard place penalties and WIDE cutoff.
        layers = {(i, j): [0.0] for i in range(25) for j in range(15)}
        ways = Ways(Terrain(layers, set(), {}, set(), {}, {}))
        orig_scipy = gmod._HAS_SCIPY
        try:
            gmod._HAS_SCIPY = False
            g = Guide(ways, (22.5, 0.0, 7.5))
            g.start_from((2.5, 2.0, 7.5), 'Wood')
            c_init = g.remaining((2.5, 2.0, 7.5), 'Wood')
            self.assertTrue(math.isfinite(c_init))
            self.assertFalse(math.isfinite(g._last_origin_cost))
            for x in range(6, 16):
                g.places[(g.spot((x, 7, 0)), 'Wood')] = [0, 5]
            g.stale = True
            c_limited = g.remaining((2.5, 2.0, 7.5), 'Wood')
            self.assertGreater(c_limited, c_init)
            # Compare against unlimited pure-Python settle (no origin WIDE cutoff).
            g.origin = None
            g.stale = True
            c_unlim = g.remaining((2.5, 2.0, 7.5), 'Wood')
            self.assertAlmostEqual(c_limited, c_unlim, places=6)
        finally:
            gmod._HAS_SCIPY = orig_scipy

    def test_settle_scipy_limit_parity(self):
        from ballance.autoplay import guide as gmod

        if not gmod._HAS_SCIPY:
            self.skipTest('requires scipy')

        # Guide._settle_scipy() with sparse hard_by_bidx & WIDE limit matches unlimited Dijkstra
        # and the pure-Python fallback.
        layers = {(i, j): [0.0] for i in range(25) for j in range(15)}
        ways = Ways(Terrain(layers, set(), {}, set(), {}, {}))
        g = Guide(ways, (22.5, 0.0, 7.5))
        g.start_from((2.5, 2.0, 7.5), 'Wood')
        c_init = g.remaining((2.5, 2.0, 7.5), 'Wood')
        self.assertTrue(math.isfinite(g._last_origin_cost))
        # Add hard place penalties and re-settle (triggers sparse sb index + limit).
        for x in range(6, 16):
            g.places[(g.spot((x, 7, 0)), 'Wood')] = [0, 5]
        g.stale = True
        c_limited = g.remaining((2.5, 2.0, 7.5), 'Wood')
        self.assertGreater(c_limited, c_init)
        # Compare against unlimited SciPy settle.
        g._last_origin_cost = math.inf
        g.stale = True
        c_unlim = g.remaining((2.5, 2.0, 7.5), 'Wood')
        self.assertAlmostEqual(c_limited, c_unlim, places=6)
        # Compare against pure-Python fallback.
        orig_scipy = gmod._HAS_SCIPY
        try:
            gmod._HAS_SCIPY = False
            g.stale = True
            c_py = g.remaining((2.5, 2.0, 7.5), 'Wood')
        finally:
            gmod._HAS_SCIPY = orig_scipy
        self.assertAlmostEqual(c_limited, c_py, places=6)


class GenericAutoplayMechanismTests(unittest.TestCase):
    """Unit coverage for generic terrain, guide, objective, and handoff fixes."""

    @staticmethod
    def _mk_state(
        at=(0.0, 2.0, 0.0), ball='Wood', vel=(0.0, 0.0, 0.0), *,
        frame=100, deaths=0, checkpoints=0, finished=False, bodies=None, turns=None,
    ) -> State:
        return State(
            frame=frame,
            deaths=deaths,
            checkpoints=checkpoints,
            finished=finished,
            ball=ball,
            at=tuple(float(v) for v in at),
            velocity=tuple(float(v) for v in vel),
            bodies=bodies,
            next=None,
            turns=turns,
        )

    def test_placeholder_suffix_and_non_physical_template_parts(self):
        from ballance.autoplay.modules import NO_GROUND_PARTS, PLACEHOLDER

        self.assertIsNotNone(PLACEHOLDER.match('P_Modul_18_01'))
        self.assertIsNotNone(PLACEHOLDER.match('P_Modul_18_01a'))
        self.assertIsNotNone(PLACEHOLDER.match('P_Ball_Paper_02B'))
        self.assertIsNone(PLACEHOLDER.match('P_Modul_18_01_Extra'))
        self.assertIn('P_Modul_19_Axis', NO_GROUND_PARTS)
        self.assertIn('P_Modul_08_Fix', NO_GROUND_PARTS)

    def test_holding_preserves_offcenter_monorail_crest_and_rejects_outer_skirt(self):
        # Single-tube rail along +X (j=5 is crest at h=10.0, j=4 drops 0.12 < SLIDE,
        # j=6 drops 0.50 > SLIDE, j=3 drops sharply > SLIDE+0.15).
        layers = {}
        faces = {}
        for i in range(0, 8):
            layers[(i, 5)] = [10.0]
            layers[(i, 4)] = [9.88]
            layers[(i, 6)] = [9.50]
            layers[(i, 3)] = [8.50]
            for j in (3, 4, 5, 6):
                faces[(i, j)] = [-0.5]
        beams: set = set()
        kept = _holding(layers, faces, beams)
        self.assertIn((4, 5), kept)
        self.assertIn((4, 5, 10.0), beams)
        # Outer rail flank next to a rising wall should be excluded as non-holding.
        flank_layers = {}
        flank_faces = {}
        for i in range(0, 8):
            flank_layers[(i, 5)] = [10.0]
            flank_layers[(i, 6)] = [11.2]
            flank_layers[(i, 7)] = [12.0]
            for j in (5, 6, 7):
                flank_faces[(i, j)] = [-0.5]
        flank_beams: set = set()
        flank_kept = _holding(flank_layers, flank_faces, flank_beams)
        self.assertNotIn((4, 5, 10.0), flank_beams)
        self.assertNotIn((4, 5), flank_kept)

    def test_guide_cliff_trap_flap_flight_wall_skirt_and_fan_path(self):
        from ballance.autoplay.guide import (
            _fan_path_clear, _is_smooth_curved_ramp, _is_wall_skirt_climb,
            _trafo_is_cliff_trap, _unstable_flight_endpoint,
        )

        # Cliff-trap trafo: steep downhill slope (> Stone limit) ending abruptly in void.
        slope_layers = {(i, 5): [20.0 - 0.8 * i] for i in range(0, 9)}
        self.assertTrue(_trafo_is_cliff_trap(slope_layers, 5.5, 16.0, 5.5, 'Stone'))
        flat_layers = {(i, 5): [20.0] for i in range(0, 16)}
        self.assertFalse(_trafo_is_cliff_trap(flat_layers, 5.5, 20.0, 5.5, 'Stone'))

        # Unstable flight endpoint rejects active launch/landing on flap blades,
        # while allowing near-zero-speed vertical drops through opened trapdoors.
        on_top = {(1, 1, 0): 'P_Modul_19_Flaps_01'}
        self.assertTrue(_unstable_flight_endpoint(on_top, (1, 1, 0), (5, 1, 0), speed=0.4, fall=1.0))
        self.assertFalse(_unstable_flight_endpoint(on_top, (1, 1, 0), (1, 1, 1), speed=0.05, fall=5.0))

        # 2-cell vertical wall Minkowski skirt vs smooth >= 5-cell curved ramp.
        wall = {(4, 5): [0.0], (5, 5): [0.0], (6, 5): [0.9], (7, 5): [1.8], (8, 5): [1.8]}
        self.assertTrue(_is_wall_skirt_climb(wall.get, 5, 5, 1, 0, 0.0, 0.9, 1.0))
        ramp = {
            (i, 5): [0.02 * (i * i)]
            for i in range(0, 14)
        }
        self.assertTrue(_is_smooth_curved_ramp(ramp.get, 10, 5, 1, 0, ramp[(10, 5)][0], ramp[(11, 5)][0]))

        # Extended fan glide path clearance: open air passes, solid mid-span wall fails.
        open_t = Terrain({(0, 0): [0.0], (20, 0): [5.0]}, set(), {}, set(), {})
        self.assertTrue(_fan_path_clear(open_t, 0.5, 0.5, 12.0, 20.5, 0.5, 7.0))
        walled_t = Terrain(
            {(0, 0): [0.0], (20, 0): [5.0]},
            set(),
            {},
            set(),
            {},
            spans={(10, 0): [(0.0, 20.0)]},
        )
        self.assertFalse(_fan_path_clear(walled_t, 0.5, 0.5, 12.0, 20.5, 0.5, 7.0))

    def test_objectives_reached_and_actions_contracts(self):
        from ballance.autoplay.seek import (
            ClearFan, ClimbHelix, EscortChute, EscortConvoy, FlipFlaps, RideRaft,
            SurfBall, TipSeesaw,
        )

        # PressSwitch default with weight keeps material=None and 3 actions;
        # weight_ball overrides material for dual-ball switches.
        sw = BridgeSwitch('P_Modul_37_01', (10.0, 0.0, 0.0), (1.0, 0.0))
        ps_def = PressSwitch(sw, body=1, weight=(2, (6.0, 0.0, 0.0)))
        self.assertIsNone(ps_def.material)
        st_ps = self._mk_state(
            at=(4.0, 2.0, 0.0), ball='Wood', bodies={2: ('P_Box_01', (6.0, 0.0, 0.0))},
        )
        self.assertEqual(len(ps_def.actions(st_ps)), 3)
        ps_dual = PressSwitch(sw, body=1, weight=(2, (6.0, 0.0, 0.0)), weight_ball='Stone')
        self.assertEqual(ps_dual.material, 'Stone')

        # ClearFan reaches when body pushed >= 4.2u away or dropped below fan base.
        cf = ClearFan('P_Modul_18_01', 10, (0.0, 0.0, 0.0), (-5.0, 0.0, 0.0), (1.0, 0.0))
        self.assertFalse(cf.reached(self._mk_state(bodies={10: ('P_Box_01', (1.0, 0.0, 0.0))})))
        self.assertTrue(cf.reached(self._mk_state(bodies={10: ('P_Box_01', (5.0, 0.0, 0.0))})))
        self.assertTrue(cf.reached(self._mk_state(bodies={10: ('P_Box_01', (0.0, -3.0, 0.0))})))

        # FlipFlaps includes exit brake and suppresses back variant when through=True.
        ident = (1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0)
        rot90 = (0.0, -1.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 1.0)
        ff = FlipFlaps('P_Modul_19_01', 20, (0.0, 0.0, 0.0), (1.0, 0.0), ident, through=True)
        acts = ff.actions(self._mk_state(at=(-6.0, 2.0, 0.0), ball='Stone'))
        self.assertTrue(acts and all(lbl == 'flip flaps through' for lbl, _ in acts))
        self.assertFalse(ff.reached(self._mk_state(at=(0.0, 2.0, 0.0), turns={20: rot90})))
        self.assertTrue(ff.reached(self._mk_state(at=(6.0, 2.0, 0.0), turns={20: rot90})))

        # TipSeesaw latches when local axis tilts below -0.10 in world Y.
        ts = TipSeesaw(
            'P_Modul_30_01', 30, (0.0, 0.0, 0.0), (8.0, 2.0, 0.0),
            (1.0, 0.0), (1.0, 0.0, 0.0), through=True,
        )
        self.assertFalse(ts.reached(self._mk_state(at=(9.0, 2.0, 0.0), turns={30: ident})))
        tipped = (0.9, -0.4, 0.0, 0.4, 0.9, 0.0, 0.0, 0.0, 1.0)
        self.assertTrue(ts.reached(self._mk_state(at=(9.0, 2.0, 0.0), turns={30: tipped})))

        # SurfBall, ClimbHelix upper/exit bounds, RideRaft lateral check, EscortChute, EscortConvoy.
        sb = SurfBall('P_Ball_Paper_01', 40, (0.0, 0.0, 0.0), (4.0, 0.0, 0.0), (1.0, 0.0), 20.0, (32.0, 1.0, 0.0))
        self.assertTrue(sb.reached(self._mk_state(at=(31.0, 0.0, 0.0), ball='Paper')))
        self.assertFalse(sb.reached(self._mk_state(at=(31.0, 0.0, 0.0), ball='Wood')))

        hx = ClimbHelix(
            'Helix_0_0', (0.0, 0.0), 4.0, 3.6, 1.0,
            (4.0, 0.0, -10.0), (4.0, 0.0), 40.0, ((4.0, 15.0), (0.0, 25.0)),
        )
        self.assertTrue(hx.reached(self._mk_state(at=(0.0, 42.0, 22.0), ball='Wood')))
        self.assertFalse(hx.reached(self._mk_state(at=(0.0, 65.0, 22.0), ball='Wood')))
        self.assertFalse(hx.reached(self._mk_state(at=(0.0, 42.0, 4.0), ball='Wood')))

        rr = RideRaft('Raft_0_0', (1.0, 0.0), (0.0, 0.0, 0.0), ((1, 2, 3, 4),), 50.0, (60.0, 0.0, 0.0))
        self.assertEqual(rr.hurdle_fans, ())
        self.assertTrue(rr.reached(self._mk_state(at=(55.0, 0.0, 2.0))))
        self.assertFalse(rr.reached(self._mk_state(at=(55.0, 0.0, 8.0))))

        ec = EscortChute(
            'Escort_0_0', (0.0, 0.0, 0.0), 50, (1.0, 0.0), (5.0, 0.0, 0.0),
            ((10.0, -5.0, 0.0),), (), None, (40.0, -20.0, 0.0),
        )
        self.assertTrue(ec.reached(self._mk_state(at=(38.0, -18.0, 0.0), ball='Paper')))
        self.assertFalse(ec.reached(self._mk_state(at=(38.0, -18.0, 0.0), ball='Stone')))

        cv = EscortConvoy(
            'Convoy_0_0', (0.0, 0.0, 0.0), (0.0, -1.0), 0.0, (1, 2, 3, 4, 5, 6),
            None, None, (5.0, -50.0, -100.0), (5.0, -50.0, -110.0), 1, 100.0,
            (0.0, -55.0, -120.0), (0.0, -40.0, -150.0),
        )
        self.assertEqual(cv.approach, (0.0, 0.0, 0.0))
        self.assertTrue(cv.reached(self._mk_state(at=(2.0, -42.0, -148.0), ball='Paper')))
        self.assertFalse(cv.reached(self._mk_state(at=(2.0, -42.0, -148.0), ball='Stone')))
        self.assertTrue(cv.reached(self._mk_state(at=(99.0, -99.0, 99.0), ball='Stone', finished=True)))

        # RaiseLift accepts exit_to and DropBridge accepts back/retreat.
        rl = RaiseLift('P_Modul_03_01', 60, (0.0, 0.0, 0.0), ((3.0, 0.0),), (-6.0, 0.0, 0.0), exit_to=(8.0, 0.0))
        self.assertEqual(rl.exit_to, (8.0, 0.0))
        db = DropBridge('P_Modul_25_01', 70, (0.0, 0.0, 0.0), (1.0, 0.0), back=4.0, retreat=(0.0, 5.0))
        self.assertEqual(db.back, 4.0)
        self.assertEqual(db.retreat, (0.0, 5.0))

    def test_checkpoint_entry_lost_accepts_airborne_landing_on_solid_deck(self):
        sv = object.__new__(Solver)
        layers = {(i, j): [-50.0] for i in range(-4, 5) for j in range(-4, 5)}
        sv.ground = Terrain(layers, set(), {}, set(), {})
        # Floating off an exit fan at y=-44 (6u above floor -50) settling onto y=-48.
        before = self._mk_state(at=(0.5, -44.0, 0.5), ball='Paper', vel=(0.0, -0.33, 0.0), checkpoints=1)
        landed = self._mk_state(at=(0.5, -48.0, 0.5), ball='Paper', vel=(0.0, 0.0, 0.0), checkpoints=1)
        self.assertFalse(sv._checkpoint_entry_lost(before, landed))
        # Still falling fast -> lost.
        falling = self._mk_state(at=(0.5, -48.0, 0.5), ball='Paper', vel=(0.0, -0.4, 0.0), checkpoints=1)
        self.assertTrue(sv._checkpoint_entry_lost(before, falling))
        # Genuine drop from a solid upper pad onto a lower ledge > 4u below -> lost.
        upper_before = self._mk_state(at=(0.5, -48.0, 0.5), ball='Paper', vel=(0.0, 0.0, 0.0), checkpoints=1)
        layers[(3, 3)] = [-56.0]
        dropped = self._mk_state(at=(3.5, -54.0, 3.5), ball='Paper', vel=(0.0, 0.0, 0.0), checkpoints=1)
        self.assertTrue(sv._checkpoint_entry_lost(upper_before, dropped))

    def test_helix_runway_offset_and_convoy_detection_guards(self):
        sv = object.__new__(Solver)
        # Straight runway centered at x=343 along +Z feeding entry at x=344.5, with a jump gap at z=-710.
        layers = {}
        for z in range(-990, -630):
            if -730 <= z <= -690:
                continue
            for x in range(339, 348):
                layers[(x, z)] = [-600.0]
        sv.ground = Terrain(layers, set(), {}, set(), {'PE_Balloon_01': (0.0, -40.0, -150.0)})
        # Tangent +Z -> perp is (-1, 0), so offset from 344.5 to ~343.0 is +1.5.
        off = sv._helix_runway_offset(344.5, -674.0, -628.0, 0.0, 1.0, -1.0, 0.0)
        self.assertAlmostEqual(off, 1.5, delta=0.5)

        # _convoy_pockets detects >=22-cell wide side pockets at ±7u and ignores short stubs.
        pk_layers = {}
        for z in range(0, 60):
            pk_layers[(0, z)] = [0.0]
            if 10 <= z <= 37:
                pk_layers[(7, z)] = [0.2]
            if 44 <= z <= 53:
                pk_layers[(-7, z)] = [0.2]
        pockets = Solver._convoy_pockets(pk_layers.get, 0.0, 1.0, -1.0, 0.0, 0.0, 0.0, 59.0)
        self.assertEqual(len(pockets), 1)
        self.assertEqual(pockets[0][:2], (9.0, 31.0))

        # _escort_convoys rejects < 6 loose stones and twin-rail 2x4 parallel raft clusters.
        sv.fans = [FanField((0.0, -10.0, -100.0), (0.0, 10.0, -100.0))]
        sv.trafos = {}
        sv.goals = ['PE_Balloon_01']
        st_few = self._mk_state(
            bodies={i: (f'P_Ball_Stone_0{i}', (0.0, 0.0, -float(i * 4))) for i in range(1, 6)},
        )
        ways = Ways(Terrain({(0, 0): [0.0]}, set(), {}, set(), {}))
        self.assertEqual(sv._escort_convoys(1, st_few, st_few, ways), [])
        # Twin-rail 2x4 parallel stones (4u apart laterally) must be rejected as non-single-lane.
        twin_bodies = {}
        bid = 1
        for k in range(4):
            twin_bodies[bid] = (f'P_Ball_Stone_0{bid}', (-2.0, 0.0, -float(k * 4)))
            bid += 1
            twin_bodies[bid] = (f'P_Ball_Stone_0{bid}', (2.0, 0.0, -float(k * 4)))
            bid += 1
        st_twin = self._mk_state(bodies=twin_bodies)
        self.assertEqual(sv._escort_convoys(1, st_twin, st_twin, ways), [])

    def test_root_goal_skips_race_and_preserves_shortened_sim(self):
        from ballance.autoplay.solve import _Attempt

        class _FakeSim:
            def __init__(self, state):
                self.state = state
                self.closed = False

            def fork(self):
                return _FakeSim(self.state)

            def step(self, frames, keys):
                del frames, keys
                return self.state

            def close(self):
                self.closed = True

        st = self._mk_state(at=(2.5, 2.0, 2.5), ball='Wood', frame=500, finished=True)
        root_sim = _FakeSim(st)
        t = ground((0, 6, 0, 6, 0))
        sk = Seeker(Guide(t, (4.5, 0.0, 4.5)), root_sim)
        raced_called = False

        def _boom(*_args, **_kwargs):
            nonlocal raced_called
            raced_called = True
            return sk.root

        sk.race = _boom  # type: ignore[method-assign]
        att = _Attempt(sk, goal=sk.root, approach=['step 10 0'], approach_labels=['escort'], entry=root_sim)
        sv = object.__new__(Solver)
        leg = sv._make_leg(1, self._mk_state(frame=400), att, race=True, shorten=True)
        self.assertFalse(raced_called)
        self.assertEqual(leg.frames, 100)
        self.assertFalse(root_sim.closed)
        taken = att.take_game()
        self.assertIsNotNone(taken)
        self.assertFalse(taken.closed)
        self.assertIsNot(taken, root_sim)
        taken.close()
        att.close()
        self.assertTrue(root_sim.closed)


class AutoplayRegressionAndOptimizationTests(unittest.TestCase):
    @staticmethod
    def _mk_state(
        *, at=(0.0, 2.0, 0.0), ball='Wood', frame=0, checkpoints=0, deaths=0,
        finished=False, bodies=None, turns=None,
    ) -> State:
        return State(
            frame=frame, ball=ball, at=at, velocity=(0.0, 0.0, 0.0),
            checkpoints=checkpoints, next=checkpoints + 1, deaths=deaths,
            finished=finished, bodies=bodies, turns=turns,
        )

    def test_early_stop_prefix_rules(self):
        from ballance.autoplay.seek import EARLY_STOP_DROP, EARLY_STOP_STALL
        from ballance.autoplay.steer import SteerPoint

        sk = object.__new__(Seeker)
        sk.early_stop = False
        seg = [(0.0, 10.0, 0.0), (5.0, 7.0, 0.0)]
        plain_pts = [SteerPoint(5.0, 0.0)]
        self.assertEqual(sk._early_stop_prefix(12.0, seg, 300, plain_pts), '')

        sk.early_stop = True
        prefix = sk._early_stop_prefix(12.0, seg, EARLY_STOP_STALL + 20, plain_pts)
        self.assertEqual(prefix, f'miny={7.0 - EARLY_STOP_DROP:.1f} stall={EARLY_STOP_STALL} ')

        # Short steer suppresses stall=
        short_prefix = sk._early_stop_prefix(12.0, seg, EARLY_STOP_STALL + 10, plain_pts)
        self.assertEqual(short_prefix, f'miny={7.0 - EARLY_STOP_DROP:.1f} ')

        # Any vertical/wait/push/hold point suppresses stall=
        for special in (
            SteerPoint(5.0, 0.0, y=9.0),
            SteerPoint(5.0, 0.0, wait=20),
            SteerPoint(5.0, 0.0, push=True),
            SteerPoint(5.0, 0.0, hold=15),
        ):
            out = sk._early_stop_prefix(12.0, seg, EARLY_STOP_STALL + 50, [special])
            self.assertEqual(out, f'miny={7.0 - EARLY_STOP_DROP:.1f} ')

    def test_attempt_take_goal_game_aliasing_and_dedup_close(self):
        from ballance.autoplay.solve import _Attempt

        class _FakeSim:
            def __init__(self, state):
                self.state = state
                self.close_calls = 0

            def fork(self):
                return _FakeSim(self.state)

            def step(self, frames, keys):
                del frames, keys
                return self.state

            def close(self):
                self.close_calls += 1

        st = self._mk_state(at=(2.5, 2.0, 2.5), ball='Wood', frame=100)
        t = ground((0, 6, 0, 6, 0))

        # Case 1: goal.sim is entry -> transferred directly, entry cleared, close() doesn't close it
        entry_sim = _FakeSim(st)
        sk1 = Seeker(Guide(t, (4.5, 0.0, 4.5)), entry_sim)
        att1 = _Attempt(sk1, goal=sk1.root, entry=entry_sim)
        taken1 = att1.take_goal_game(sk1.root)
        self.assertIs(taken1, entry_sim)
        self.assertIsNone(att1.entry)
        att1.close()
        self.assertEqual(entry_sim.close_calls, 0)
        taken1.close()
        self.assertEqual(entry_sim.close_calls, 1)

        # Case 2: goal.sim is root_sim with entry=None -> forks so caller keeps root_sim intact
        root_sim = _FakeSim(st)
        sk2 = Seeker(Guide(t, (4.5, 0.0, 4.5)), root_sim)
        att2 = _Attempt(sk2, goal=sk2.root, entry=None)
        taken2 = att2.take_goal_game(sk2.root)
        self.assertIsNot(taken2, root_sim)
        att2.close()
        self.assertEqual(root_sim.close_calls, 0)
        self.assertEqual(taken2.close_calls, 0)

        # Case 3: shared sim across goal and extra_goals -> first take forks, close() deduplicates
        shared_sim = _FakeSim(st)
        sk3 = Seeker(Guide(t, (4.5, 0.0, 4.5)), _FakeSim(st))
        n_a = SimpleNamespace(sim=shared_sim)
        n_b = SimpleNamespace(sim=shared_sim)
        att3 = _Attempt(sk3, goal=n_a, extra_goals=[n_b])
        taken3 = att3.take_goal_game(n_a)
        self.assertIsNot(taken3, shared_sim)
        self.assertIs(n_b.sim, shared_sim)
        att3.close()
        self.assertEqual(shared_sim.close_calls, 1)

    def test_seeker_check_stagnant_objective_and_plateau(self):
        st_far = self._mk_state(at=(0.0, 2.0, 0.0))
        t = ground((0, 60, 0, 6, 0))
        guide = Guide(t, (55.5, 0.0, 2.5))

        # Objective closed-island stagnation
        sk_obj = object.__new__(Seeker)
        sk_obj.racing = False
        sk_obj.objective = ReachFloor('test', (50.0, 0.0, 2.0))
        sk_obj.base = guide
        sk_obj.plateau_tries = 0
        sk_obj.tries = 900
        sk_obj._stag_tries = 0
        sk_obj._stag_nodes = 0
        sk_obj._stag_best_left = math.inf
        sk_obj._stagnant = False
        sk_obj.nodes = {i: SimpleNamespace(left=100.0, state=st_far) for i in range(10)}
        self.assertFalse(sk_obj._check_stagnant())
        self.assertEqual(sk_obj._stag_tries, 900)
        sk_obj.tries = 1800
        sk_obj.nodes[10] = SimpleNamespace(left=98.0, state=st_far)
        self.assertTrue(sk_obj._check_stagnant())
        self.assertTrue(sk_obj._stagnant)

        # Sector plateau requires 2 consecutive flat ticks (growth <= 15) and best_d > 35.0
        sk_sec = object.__new__(Seeker)
        sk_sec.racing = False
        sk_sec.objective = None
        sk_sec.base = guide
        sk_sec.plateau_tries = 500
        sk_sec.tries = 1000
        sk_sec._stag_tries = 0
        sk_sec._stag_nodes = 0
        sk_sec._stag_prev_nodes = 10
        sk_sec._stag_best_dist = 55.0
        sk_sec._stag_best_left = 100.0
        sk_sec._stag_dist_tries = 400
        sk_sec._stag_flat_ticks = 0
        sk_sec._stagnant = False
        sk_sec.nodes = {i: SimpleNamespace(left=95.0, state=st_far) for i in range(12)}
        # Tick 1: flat_ticks becomes 1 -> not stagnant yet
        self.assertFalse(sk_sec._check_stagnant())
        self.assertEqual(sk_sec._stag_flat_ticks, 1)
        # Surge of > 15 nodes resets flat_ticks
        for i in range(12, 35):
            sk_sec.nodes[i] = SimpleNamespace(left=95.0, state=st_far)
        self.assertFalse(sk_sec._check_stagnant())
        self.assertEqual(sk_sec._stag_flat_ticks, 0)
        # Two consecutive flat ticks trigger stagnation
        self.assertFalse(sk_sec._check_stagnant())
        self.assertTrue(sk_sec._check_stagnant())
        self.assertTrue(sk_sec._stagnant)

    def test_refiner_strips_early_stop_and_pace_prefixes(self):
        from ballance.autoplay.refine import Refiner

        ref = object.__new__(Refiner)
        ref.road = [(float(i), 2.0, 0.0) for i in range(25)]
        ref.steer_guides = []
        ref.cmd_spans = []
        spans = [
            ((0.0, 2.0, 0.0), (10.0, 2.0, 0.0), 'steer 120 0 miny=-12.0 stall=180 pace=0.8 5,0;10,0'),
            ((10.0, 2.0, 0.0), (20.0, 2.0, 0.0), 'steer 120 0 pace=0.9 miny=-8.0 15,0;20,0'),
        ]
        ref._build_steer_guides(spans)
        self.assertEqual(len(ref.steer_guides), 2)
        self.assertEqual([(p.x, p.z) for p in ref.steer_guides[0][2]], [(5.0, 0.0), (10.0, 0.0)])
        self.assertEqual([(p.x, p.z) for p in ref.steer_guides[1][2]], [(15.0, 0.0), (20.0, 0.0)])

    def test_seek_level_cli_speedrun_flag_parsing(self):
        import importlib.util

        spec = importlib.util.spec_from_file_location(
            'ballance_seek_level_cli', ROOT / 'scripts' / 'ballance_seek_level.py',
        )
        assert spec is not None and spec.loader is not None
        mod = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(mod)

        args_default = mod._parse_args(['1', '--game', 'g', '--work', 'w'])
        self.assertFalse(args_default.speedrun)
        self.assertFalse(args_default.quick)
        self.assertFalse(args_default.speedrun and not args_default.quick)

        args_speed = mod._parse_args(['1', '--game', 'g', '--work', 'w', '--speedrun'])
        self.assertTrue(args_speed.speedrun and not args_speed.quick)

        args_both = mod._parse_args(['1', '--game', 'g', '--work', 'w', '--speedrun', '--quick'])
        self.assertFalse(args_both.speedrun and not args_both.quick)

    def test_backtrack_sector_ball_overrides_and_restores(self):
        from ballance.autoplay.solve import Leg, _SectorCandidate

        class _FakeSim:
            def __init__(self, state):
                self.state = state
                self.closed = False

            def fork(self):
                return _FakeSim(self.state)

            def step(self, frames, keys):
                del frames, keys
                return self.state

            def close(self):
                self.closed = True

        t = ground((0, 20, 0, 6, 0))
        t.marks = {'CP1': (15.5, 0.0, 2.5), 'END': (18.5, 0.0, 2.5)}
        ways = Ways(t, trafos={'P_Trafo_Stone_01': (8.5, 0.0, 2.5)})
        sv = object.__new__(Solver)
        sv.ground = t
        sv.goals = ['CP1', 'END']
        sv._goal_ball_overrides = {}
        sv._dp_min_sector = 1
        sv.log = lambda _msg: None
        sv._sector_goal_balls = lambda _sec: frozenset(('Wood', 'Stone'))
        sv._ball_plan = lambda **_kw: None
        sv._bodies = lambda sim: sim.state
        sv.ways = lambda _st: ways
        sv._next_sector_dir = lambda _sec: None

        seen_overrides: list[frozenset[str] | None] = []
        st_start = self._mk_state(at=(2.5, 2.0, 2.5), ball='Wood', frame=10)
        st_mid_stone = self._mk_state(at=(15.5, 2.0, 2.5), ball='Stone', frame=100, checkpoints=1)
        st_end = self._mk_state(at=(18.5, 2.0, 2.5), ball='Stone', frame=220, checkpoints=1, finished=True)
        mid_sims: list[_FakeSim] = []

        def fake_find_leg(sector, sim, *_args, **_kwargs):
            seen_overrides.append(sv._goal_ball_overrides.get(sector))
            if sector == 1:
                ms = _FakeSim(st_mid_stone)
                mid_sims.append(ms)
                return [(Leg(1, ['step 90 0'], 90, 10, st_start, st_mid_stone, []), ms)]
            return [(Leg(2, ['step 120 0'], 120, 10, st_mid_stone, st_end, []), _FakeSim(st_end))]

        sv._find_leg_candidates = fake_find_leg
        entry_sim = _FakeSim(st_start)
        prev_cand = _SectorCandidate(
            legs=[], sim=entry_sim, frame=10, finished=False, final_state=st_start,
        )
        out = sv._backtrack_sector_ball(
            2, prev_cand, {'Wood'},
            tries=100, seeds=1, again_times=1, shorten=False, sure=False, race=False,
            keep_k=1, next_dir=None, shortcuts=0,
        )
        self.assertEqual(len(out), 1)
        self.assertEqual(seen_overrides, [frozenset({'Stone'}), None])
        self.assertEqual(sv._goal_ball_overrides, {})
        self.assertTrue(mid_sims[0].closed)
        self.assertTrue(out[0].finished)
        out[0].sim.close()

    def test_return_flap_queues_twin_only_when_route_blocked(self):
        from ballance.autoplay.seek import FlipFlaps

        t = ground((0, 32, 0, 8, 0))
        t.marks = {'END': (2.5, 0.0, 4.0)}
        ways = Ways(t)
        sv = object.__new__(Solver)
        sv.ground = t
        sv.goals = ['END']
        sv.ways = lambda _st: ways

        class _FakeGuide:
            def __init__(self, steps, kinds):
                self._steps = steps
                self.ways = SimpleNamespace(kinds=kinds)

            def start_from(self, _at, _ball):
                pass

            def steps(self, _at, _ball, _cells):
                return self._steps

            @staticmethod
            def place(node):
                return (float(node[0]) + 0.5, float(node[2]), float(node[1]) + 0.5)

        class _FakeSeeker:
            def __init__(self, lg):
                self._lg = lg
                self.closed = False

            def live_guide(self):
                return self._lg

            def close(self):
                self.closed = True

        flap = FlipFlaps(
            'P_Modul_19_01:P_Modul_19_Klappe', 7, (10.0, 0.0, 4.0), (1.0, 0.0),
            (1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0), material='Stone',
        )
        st = self._mk_state(
            at=(28.5, 2.0, 4.0), ball='Stone',
            bodies={7: ('P_Modul_19_Klappe', (15.0, 0.0, 4.0))},
            turns={7: (1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0)},
        )
        entry = SimpleNamespace(state=st)

        # Twin at x=20, z=4; unknown break near twin triggers return flap
        sk_unk = _FakeSeeker(_FakeGuide([((19, 4, 0), (22, 4, 0), 'Stone', 0)], [('unknown', '')]))
        sv._seeker = lambda *_a, **_k: sk_unk
        ret = sv._return_flap(flap, st, entry, 1)
        self.assertIsNotNone(ret)
        self.assertTrue(sk_unk.closed)
        assert ret is not None
        self.assertEqual(ret.towards, (-1.0, 0.0))

        # Route dropping cleanly through opened trapdoor below twin returns None
        sk_drop = _FakeSeeker(_FakeGuide([((19, 4, 0), (20, 4, -8), 'Stone', 0)], [('unknown', '')]))
        sv._seeker = lambda *_a, **_k: sk_drop
        self.assertIsNone(sv._return_flap(flap, st, entry, 1))
        self.assertTrue(sk_drop.closed)

    def test_room_and_tops_matches_separate_room_and_tops(self):
        from ballance.autoplay.space import room, room_and_tops, tops

        tris = [
            ((0.0, 0.0, 0.0), (4.0, 0.0, 0.0), (4.0, 0.0, 4.0)),
            ((0.0, 0.0, 0.0), (4.0, 0.0, 4.0), (0.0, 0.0, 4.0)),
            ((1.0, 0.0, 1.0), (1.0, 5.0, 1.0), (3.0, 5.0, 1.0)),
            ((2.0, 3.0, 0.5), (5.0, 4.0, 0.5), (5.0, 3.5, 3.5)),
        ]
        r_comb, t_comb = room_and_tops(tris)
        self.assertEqual(r_comb, room(tris))
        self.assertEqual(t_comb, tops(tris))

    def test_ways_regular_incremental_index_and_csr_parity(self):
        t = ground((0, 18, 0, 6, 0), (22, 34, 0, 6, 0))
        w = Ways(t, trafos={'P_Trafo_Stone_01': (6.5, 0.0, 2.5)})
        # Warm full index and CSR on w so w.regular() uses incremental patching
        w._graph_index().ensure_csr()
        reg1 = w.regular()
        self.assertIs(reg1, w.regular())
        self.assertIs(reg1.regular(), reg1)

        # Fresh uncached regular without parent _index
        w_fresh = Ways(t, trafos={'P_Trafo_Stone_01': (6.5, 0.0, 2.5)})
        reg_ref = w_fresh.regular()

        idx_inc = reg1._graph_index()
        idx_ref = reg_ref._graph_index()
        self.assertEqual(idx_inc.id_to_node, idx_ref.id_to_node)
        self.assertEqual(idx_inc.switch_bidx, idx_ref.switch_bidx)
        self.assertEqual(idx_inc.back_adj, idx_ref.back_adj)
        self.assertEqual(idx_inc.lift_adj, idx_ref.lift_adj)

        csr_inc = idx_inc.ensure_csr()
        csr_ref = idx_ref.ensure_csr()
        np.testing.assert_array_equal(csr_inc.indptr, csr_ref.indptr)
        np.testing.assert_array_equal(csr_inc.indices, csr_ref.indices)
        np.testing.assert_allclose(csr_inc.base_len, csr_ref.base_len)
        np.testing.assert_array_equal(csr_inc.edge_kb, csr_ref.edge_kb)
        np.testing.assert_array_equal(csr_inc.edge_sb, csr_ref.edge_sb)

    def test_forward_tree_exact_parity_including_parallel_edges(self):
        # Two floors joined by a jump gap PLUS a fan lift creating parallel edges on the same pair
        t = ground((0, 12, 0, 6, 0), (16, 28, 0, 6, 0), (0, 6, 6, 16, 0), (6, 20, 12, 16, 0))
        fan = FanField((2.0, -1.0, 1.0), (5.0, 12.0, 4.0))
        w = Ways(t, fans=[fan], trafos={'P_Trafo_Stone_01': (4.5, 0.0, 2.5)})
        # Inject an explicit parallel cheaper edge between two adjacent nodes to verify parallel-edge min semantics
        n_a = (1, 2, 0)
        n_b = (2, 2, 0)
        w.back[n_b].append((n_a, 0.1, w.kind(('roll', 'open'))))
        w._index = None

        start = (1.5, 2.0, 2.5)
        ft = w.forward_tree(start, 'Wood')
        self.assertIsNotNone(ft)
        assert ft is not None

        for target, gball in (
            ((10.5, 0.0, 2.5), None),
            ((10.5, 0.0, 2.5), 'Stone'),
            ((24.5, 0.0, 2.5), 'Wood'),
            ((24.5, 0.0, 2.5), 'Stone'),
            ((18.5, 0.0, 14.5), 'Wood'),
        ):
            g = Guide(w, target, goal_ball=gball)
            g.start_from(start, 'Wood')
            g_cost = g.remaining(start, 'Wood')
            ft_cost = ft.cost(target, goal_ball=gball)
            if math.isfinite(ft_cost):
                self.assertAlmostEqual(ft_cost, g_cost, places=9)
                steps = ft.steps_to(target, goal_ball=gball)
                self.assertTrue(len(steps) > 0)
                self.assertEqual(steps[0][0], (1, 2, 0))
                self.assertEqual(steps[0][2], 'Wood')
                self.assertEqual(steps[-1][1], g.goal_node)
                st = self._mk_state(at=start, ball='Wood')
                self.assertEqual(
                    Solver._target_unreachable(w, target, st, goal_ball=gball),
                    Solver._mechanism_unreachable(g, st),
                )

    def test_safe_single_cells_with_parts_incremental_parity(self):
        t = ground((0, 14, 0, 14, 0))
        w = Ways(t)
        base_safe = w.safe_single_cells(1.5)
        self.assertIn((5, 5), base_safe)
        self.assertNotIn((0, 0), base_safe)

        # Add a raised box patch on top of (5..8, 5..8)
        patch_tris = [
            ((5.0, 3.0, 5.0), (9.0, 3.0, 5.0), (9.0, 3.0, 9.0)),
            ((5.0, 3.0, 5.0), (9.0, 3.0, 9.0), (5.0, 3.0, 9.0)),
        ]
        w2 = w.with_parts(set(), [('P_Box_01', patch_tris)])
        inc_safe = w2.safe_single_cells(1.5)
        w2._safe_single_cache = None
        fresh_safe = w2.safe_single_cells(1.5)
        self.assertEqual(inc_safe, fresh_safe)
        self.assertNotIn((6, 6), inc_safe)

    def test_guide_start_from_skip_and_book_version_invalidation(self):
        # >= 256 nodes exercises _settle_scipy's unlimited initial settle
        t = ground((0, 30, 0, 10, 0))
        book = Book()
        g = Guide(t, (28.5, 0.0, 4.5), book=book)
        start = (2.5, 2.0, 4.5)
        g.start_from(start, 'Wood')
        ver0 = g._settled_book_ver
        self.assertEqual(ver0, book.version)
        c0 = g.remaining(start, 'Wood')

        # Second start_from on same unlimited settle without book changes skips _settle
        orig_settle = g._settle
        settle_calls = 0

        def counted_settle():
            nonlocal settle_calls
            settle_calls += 1
            orig_settle()

        g._settle = counted_settle  # type: ignore[method-assign]
        g.start_from((4.5, 2.0, 4.5), 'Wood')
        self.assertEqual(settle_calls, 0)
        self.assertLess(g.remaining((4.5, 2.0, 4.5), 'Wood'), c0)

        # Mutating book increments version and forces re-settle on start_from
        book.step('Wood', ('roll', 'open'), False)
        self.assertGreater(book.version, ver0)
        g.start_from(start, 'Wood')
        self.assertEqual(settle_calls, 1)

    def test_static_ways_pickle_and_holding_cache_round_trip(self):
        import pickle
        from ballance.autoplay.space import (
            export_holding_cache, ground as space_ground, ground_with, restore_holding_cache,
        )
        from ballance.core.obj import Triangle
        from ballance.extract.scene import SceneObject

        floor_tris = [
            Triangle(None, [(0.0, 0.0, 0.0), (16.0, 0.0, 0.0), (16.0, 0.0, 8.0)], None, None),
            Triangle(None, [(0.0, 0.0, 0.0), (16.0, 0.0, 8.0), (0.0, 0.0, 8.0)], None, None),
        ]
        part_tris = [
            Triangle(None, [(6.0, 1.5, 2.0), (10.0, 1.5, 2.0), (10.0, 1.5, 6.0)], None, None),
            Triangle(None, [(6.0, 1.5, 2.0), (10.0, 1.5, 6.0), (6.0, 1.5, 6.0)], None, None),
        ]
        scene = [SceneObject('Phys_Floor_01', ['Phys_Floors'], floor_tris, (8.0, 0.0, 4.0))]
        part = SceneObject('P_Box_01', ['Phys_Floor'], part_tris, (8.0, 1.5, 4.0))
        full = space_ground(scene, [part])
        fan = FanField((2.0, -1.0, 2.0), (4.0, 12.0, 5.0))
        static_ways = Ways(full, fans=[fan], trafos={'P_Trafo_Stone_01': (12.5, 0.0, 4.0)})

        holding_payload = export_holding_cache(full)
        self.assertIsNotNone(holding_payload)
        raw = pickle.dumps((full, holding_payload, static_ways), protocol=pickle.HIGHEST_PROTOCOL)
        full2, holding2, static_ways2 = pickle.loads(raw)
        restore_holding_cache(full2, holding2)
        self.assertIs(static_ways2.ground, full2)

        # Build Ways with loose part from unpickled static_ways2 (new FanField instance by value!)
        fan_copy = FanField((2.0, -1.0, 2.0), (4.0, 12.0, 5.0))
        t_ref, iw_ref, ot_ref = ground_with(scene, [], [part], full=full)
        t_rt, iw_rt, ot_rt = ground_with(scene, [], [part], full=full2)
        self.assertEqual(t_rt.layers, t_ref.layers)
        self.assertEqual(iw_rt, iw_ref)
        self.assertEqual(ot_rt, ot_ref)

        w_ref = Ways(t_ref, fans=[fan], trafos={'P_Trafo_Stone_01': (12.5, 0.0, 4.0)},
                     in_way=iw_ref, on_top=ot_ref, base_ways=static_ways)
        w_rt = Ways(t_rt, fans=[fan_copy], trafos={'P_Trafo_Stone_01': (12.5, 0.0, 4.0)},
                    in_way=iw_rt, on_top=ot_rt, base_ways=static_ways2)
        self.assertEqual(w_rt.back, w_ref.back)
        self.assertEqual(w_rt.lifts, w_ref.lifts)
        self.assertEqual(w_rt.kinds, w_ref.kinds)

    def test_static_disk_cache_opt_out_and_corrupt_fallback(self):
        with TemporaryDirectory() as td:
            root = Path(td)
            game = root / 'game'
            lvl_dir = game / '3D Entities' / 'Level'
            lvl_dir.mkdir(parents=True)
            lvl_file = lvl_dir / 'Level_01.NMO'
            lvl_file.write_bytes(b'fake-nmo-v1')
            work = root / 'work'
            sv = Solver(Nmo(sys.executable), game, 1, work, log=lambda _m: None)
            p1 = sv._static_cache_path()
            self.assertIsNotNone(p1)
            assert p1 is not None

            # Changing level content changes the content-addressed cache key
            lvl_file.write_bytes(b'fake-nmo-v2')
            sv2 = Solver(Nmo(sys.executable), game, 1, work, log=lambda _m: None)
            p2 = sv2._static_cache_path()
            self.assertIsNotNone(p2)
            self.assertNotEqual(p1, p2)

            # Corrupt cache file degrades gracefully to None without raising
            p2.parent.mkdir(mode=0o700, parents=True, exist_ok=True)
            p2.write_bytes(b'not-a-valid-pickle')
            try:
                self.assertIsNone(sv2._load_static_cache())
            finally:
                p2.unlink(missing_ok=True)

            # BALLANCE_NO_STATIC_CACHE=1 disables cache path resolution
            old = os.environ.get('BALLANCE_NO_STATIC_CACHE')
            os.environ['BALLANCE_NO_STATIC_CACHE'] = '1'
            try:
                sv3 = Solver(Nmo(sys.executable), game, 1, work, log=lambda _m: None)
                self.assertIsNone(sv3._static_cache_path())
            finally:
                if old is None:
                    os.environ.pop('BALLANCE_NO_STATIC_CACHE', None)
                else:
                    os.environ['BALLANCE_NO_STATIC_CACHE'] = old

    def test_supports_steer_early_stop_caches_and_clears(self):
        from unittest.mock import patch
        from ballance.runtime import control

        control.clear_capability_cache()
        fake_nmo = Nmo(sys.executable)
        fake_proc = SimpleNamespace(stderr='usage: steer ... [miny=Y] [stall=N]\n')
        with (
            patch.object(control.harness, 'ensure', return_value=Path('/tmp/scene.nmo')),
            patch.object(control.subprocess, 'run', return_value=fake_proc) as mock_run,
        ):
            self.assertTrue(control.supports_steer_early_stop(fake_nmo))
            self.assertTrue(control.supports_steer_early_stop(fake_nmo))
            self.assertEqual(mock_run.call_count, 1)
            control.clear_capability_cache()
            self.assertTrue(control.supports_steer_early_stop(fake_nmo))
            self.assertEqual(mock_run.call_count, 2)


if __name__ == '__main__':
    unittest.main()
