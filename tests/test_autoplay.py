"""Regression checks for reusable route operations."""

import sys
import unittest
from dataclasses import replace
from pathlib import Path
from types import SimpleNamespace

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

import numpy as np

from ballance.autoplay.book import Book
from ballance.autoplay.guide import NOWHERE, SETTLE_TRIES, Flight, Guide, Lift, Ways, part_kind
from ballance.autoplay.modules import BridgeSwitch, FanField, Pusher
from ballance.autoplay.seek import LowerStack, PressSwitch, Seeker, SlidePusher
from ballance.autoplay.solve import Solver
from ballance.autoplay.space import _holding
from ballance.autoplay.steer import format_points, parse
from ballance.autoplay.terrain import Terrain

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


if __name__ == '__main__':
    unittest.main()
