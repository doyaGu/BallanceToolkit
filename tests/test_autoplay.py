"""Regression checks for reusable route operations."""

import sys
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from ballance.autoplay.book import Book
from ballance.autoplay.guide import NOWHERE, SETTLE_TRIES, Guide, Ways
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
        terrain = ground((0, 10, 0, 4, 0), (16, 40, 0, 4, 0), (46, 56, 0, 4, 0))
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

    def test_a_retry_can_relax_flight_doubt_without_forgetting_failures(self):
        terrain = ground((0, 10, 0, 4, 0), (16, 26, 0, 4, 0))
        ways = Ways(terrain)
        goal, start = (24.5, 0.0, 1.5), (1.5, 2.0, 1.5)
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


if __name__ == '__main__':
    unittest.main()
