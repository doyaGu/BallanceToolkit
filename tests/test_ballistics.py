"""Unit tests for M2 calibrated closed-form ballistics, multi-band drops, and long glides."""

from __future__ import annotations

import math
import sys
import unittest
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from ballance.autoplay.ballistics import (
    BALL_FLIGHT_PARAMS,
    damped_arc_points,
    decay_integral,
    fall_time_frames,
    hull_gain,
    max_horizontal_reach,
    required_launch_speed,
)
from ballance.autoplay.guide import FLIGHT, Guide, Ways
from ballance.autoplay.terrain import Terrain


def _flat_terrain(*boxes: tuple[int, int, int, int, float], spans: dict | None = None) -> Terrain:
    layers: dict[tuple[int, int], list[float]] = {}
    for x0, x1, z0, z1, h in boxes:
        for i in range(x0, x1):
            for j in range(z0, z1):
                hs = layers.setdefault((i, j), [])
                if h not in hs:
                    hs.append(h)
                    hs.sort()
    return Terrain(layers, set(), {}, set(), {}, dict(spans or {}))


class BallisticsMathTests(unittest.TestCase):
    def test_loaded_params_match_measured_ordering(self) -> None:
        self.assertEqual(set(BALL_FLIGHT_PARAMS), {'Wood', 'Stone', 'Paper'})
        w, s, p = (BALL_FLIGHT_PARAMS[k] for k in ('Wood', 'Stone', 'Paper'))
        # Drag: Paper > Wood > Stone; terminal speed: Stone > Wood > Paper.
        self.assertGreater(p.drag, w.drag)
        self.assertGreater(w.drag, s.drag)
        self.assertGreater(s.terminal_speed, w.terminal_speed)
        self.assertGreater(w.terminal_speed, p.terminal_speed)
        # L3-S2 ~357u Paper drop is ~13.7-14.0 game seconds (~825 frames at 60 Hz).
        t_paper = float(fall_time_frames(np.array([357.0]), 0.0, p)[0])
        self.assertGreater(t_paper, 800.0)
        self.assertLess(t_paper, 850.0)

    def test_fall_time_inverts_closed_form_position_to_sub_microframe(self) -> None:
        falls = np.array([0.0, 0.5, 2.0, 10.0, 50.0, 200.0, 357.0])
        for vy0 in (0.0, -0.3, 0.25):
            for params in BALL_FLIGHT_PARAMS.values():
                ts = fall_time_frames(falls, vy0, params)
                self.assertTrue(np.all(np.isfinite(ts)))
                vt = params.terminal_speed
                A = decay_integral(ts, params.drag)
                dy = (vy0 + vt) * A - vt * ts
                err = np.max(np.abs(dy + falls))
                self.assertLess(err, 1e-6, f'{params.ball} vy0={vy0} err={err}')

    def test_square_key_hull_gives_exact_sqrt2_on_diagonal(self) -> None:
        gains = hull_gain(np.array([1.0, 0.0, 1.0, -3.0]), np.array([0.0, -2.0, 1.0, 3.0]))
        self.assertAlmostEqual(float(gains[0]), 1.0, places=12)
        self.assertAlmostEqual(float(gains[1]), 1.0, places=12)
        self.assertAlmostEqual(float(gains[2]), math.sqrt(2.0), places=12)
        self.assertAlmostEqual(float(gains[3]), math.sqrt(2.0), places=12)

        p = BALL_FLIGHT_PARAMS['Paper']
        r_card = max_horizontal_reach(50.0, 0.0, p, diagonal=False)
        r_diag = max_horizontal_reach(50.0, 0.0, p, diagonal=True)
        self.assertAlmostEqual(r_diag / r_card, math.sqrt(2.0), places=9)

    def test_required_launch_speed_decreases_with_diagonal_and_lip(self) -> None:
        w = BALL_FLIGHT_PARAMS['Wood']
        v_card, _ = required_launch_speed(
            np.array([30.0]), np.array([20.0]), 0.0, np.array([1.0]), np.array([0.0]), w,
        )
        v_diag, _ = required_launch_speed(
            np.array([30.0]), np.array([20.0]), 0.0, np.array([1.0]), np.array([1.0]), w,
        )
        v_lip, _ = required_launch_speed(
            np.array([30.0]), np.array([20.0]), 0.35, np.array([1.0]), np.array([0.0]), w,
        )
        self.assertLess(float(v_diag[0]), float(v_card[0]) - 0.1)
        self.assertLess(float(v_lip[0]), float(v_card[0]))

    def test_damped_arc_points_monotonically_descend_for_flat_drop(self) -> None:
        p = BALL_FLIGHT_PARAMS['Paper']
        t = float(fall_time_frames(np.array([100.0]), 0.0, p)[0])
        xs, ys, zs = damped_arc_points(0.0, 100.0, 0.0, 80.0, 0.0, 0.1, 0.0, t, p, samples=8)
        self.assertEqual(len(xs), 8)
        self.assertTrue(np.all(np.diff(xs) > 0.0))
        self.assertTrue(np.all(np.diff(ys) < 0.0))
        self.assertTrue(np.allclose(zs, 0.0))


class GuideDampedAndLongDropTests(unittest.TestCase):
    def test_multi_band_ray_keeps_deep_lower_deck_behind_near_ledge(self) -> None:
        # Upper platform y=30 (x=0..4); small near lip at y=28 (x=6..9) takes the first 2 ray slots;
        # deep shortcut deck at y=12 (x=14..20) must STILL get a direct flight edge from x=3.
        terrain = _flat_terrain(
            (0, 4, 0, 5, 30.0),
            (6, 9, 0, 5, 28.0),
            (14, 20, 0, 5, 12.0),
        )
        ways = Ways(terrain)
        deep_edges = [
            (u, v) for u, v in ways.flights
            if u[0] == 3 and v[0] >= 14
        ]
        self.assertTrue(deep_edges, 'near ledge shadowed deep lower deck along the same ray')

    def test_long_drop_glide_reaches_beyond_near_flight_cap_for_paper_and_wood(self) -> None:
        # High launch at y=200 (x=0..6), landing at y=0 (x=90..104) — reach ~85 > FLIGHT (36).
        self.assertGreater(85, FLIGHT)
        terrain = _flat_terrain(
            (0, 6, 0, 6, 200.0),
            (90, 104, 0, 6, 0.0),
        )
        ways = Ways(terrain)
        g = Guide(ways, (96.5, 0.0, 2.5), flight_doubt=0.0)
        # Paper glides effortlessly with 0 unknown breaks over the 85-cell / 200-drop gap.
        p_breaks, p_cost = g.break_count((2.5, 202.0, 2.5), 'Paper', exact=True)
        self.assertEqual(p_breaks, 0)
        self.assertLess(p_cost, 1000.0)
        # Verify Flight condition carries calibrated air_frames > 400 for Paper's 200u drop.
        steps = g.steps((2.5, 202.0, 2.5), 'Paper', 2000.0)
        flight_steps = [s for s in steps if ways.kinds[s[3]][0] == 'flight']
        self.assertTrue(flight_steps)
        cond = g.condition(flight_steps[0])
        self.assertIsNotNone(cond)
        self.assertGreater(cond.air_frames, 400.0)

        # Solid wall spanning full height at x=45..48 blocks the long-drop arc.
        wall_spans = {(i, j): [(-5.0, 220.0)] for i in range(44, 52) for j in range(-2, 8)}
        walled = _flat_terrain((0, 6, 0, 6, 200.0), (90, 104, 0, 6, 0.0), spans=wall_spans)
        g_wall = Guide(Ways(walled), (96.5, 0.0, 2.5), flight_doubt=0.0)
        self.assertEqual(g_wall.break_count((2.5, 202.0, 2.5), 'Paper', exact=True)[1], float('inf'))

    def test_incremental_base_ways_parity_with_long_drop_and_damped_edges(self) -> None:
        base_t = _flat_terrain(
            (0, 6, 0, 6, 80.0),
            (54, 66, 0, 6, 0.0),
            (10, 16, 0, 6, 65.0),
        )
        base_w = Ways(base_t)
        layers2 = {c: list(hs) for c, hs in base_t.layers.items()}
        layers2[(12, 2)] = [65.0, 72.0]
        t2 = Terrain(layers2, base_t.rails, {}, set(), base_t.marks, base_t.spans)
        inc = Ways(t2, base_ways=base_w)
        scr = Ways(t2)
        self.assertEqual(inc.rim, scr.rim)
        self.assertEqual(set(inc.flights), set(scr.flights))
        self._assert_flight_conditions_close(inc.flight_conditions_ball, scr.flight_conditions_ball)

    def _assert_flight_conditions_close(self, got: dict, want: dict) -> None:
        self.assertEqual(set(got), set(want))
        for key, g_val in got.items():
            w_val = want[key]
            self.assertAlmostEqual(g_val.speed, w_val.speed, places=11, msg=f'speed {key}')
            self.assertAlmostEqual(g_val.air_frames, w_val.air_frames, places=11, msg=f'air {key}')

    def test_incremental_long_drop_parity_on_add_remove_raise_and_spans(self) -> None:
        base_t = _flat_terrain(
            (0, 8, 0, 8, 120.0),
            (54, 68, 0, 12, 0.0),
            (54, 68, 30, 40, 10.0),
            (0, 8, 30, 38, 110.0),
            (95, 102, 0, 8, -20.0),
        )
        base_w = Ways(base_t)
        self.assertTrue(any(v[0] >= 54 for _, v in base_w.flights))

        # 1) Add floorless blocking wall span mid-air (x=30..33).
        wall_spans = {(i, j): [(-10.0, 130.0)] for i in range(30, 33) for j in range(0, 12)}
        t_wall = Terrain(base_t.layers, base_t.rails, {}, set(), base_t.marks, wall_spans)
        w_wall_base = Ways(t_wall)
        inc_wall = Ways(t_wall, base_ways=base_w)
        self.assertEqual(set(inc_wall.flights), set(w_wall_base.flights))
        self._assert_flight_conditions_close(inc_wall.flight_conditions_ball, w_wall_base.flight_conditions_ball)

        # 2) Remove wall span (unblock previously occluded candidate!).
        inc_unblock = Ways(base_t, base_ways=w_wall_base)
        self.assertEqual(set(inc_unblock.flights), set(base_w.flights))
        self._assert_flight_conditions_close(inc_unblock.flight_conditions_ball, base_w.flight_conditions_ball)

        # 3) Remove winning landing cells, raise launch edge, and add a new rim cell.
        layers3 = {c: list(hs) for c, hs in base_t.layers.items()}
        for i in range(54, 60):
            for j in range(0, 6):
                layers3.pop((i, j), None)
        layers3[(7, 3)] = [118.0]
        layers3[(8, 34)] = [110.0]
        t3 = Terrain(layers3, base_t.rails, {}, set(), base_t.marks, base_t.spans)
        inc3 = Ways(t3, base_ways=base_w)
        scr3 = Ways(t3)
        self.assertEqual(inc3.rim, scr3.rim)
        self.assertEqual(set(inc3.flights), set(scr3.flights))
        self._assert_flight_conditions_close(inc3.flight_conditions_ball, scr3.flight_conditions_ball)

        # 4) Shift global y_min down -> triggers full fallback and still matches scratch.
        layers4 = {c: list(hs) for c, hs in base_t.layers.items()}
        layers4[(98, 4)] = [-40.0]
        t4 = Terrain(layers4, base_t.rails, {}, set(), base_t.marks, base_t.spans)
        inc4 = Ways(t4, base_ways=base_w)
        scr4 = Ways(t4)
        self.assertEqual(set(inc4.flights), set(scr4.flights))
        self._assert_flight_conditions_close(inc4.flight_conditions_ball, scr4.flight_conditions_ball)

    def test_damped_near_drop_lowers_paper_required_speed(self) -> None:
        # ~34-cell diagonal drop of 20u (within FLIGHT=36): vacuum v ~ 0.70 rejects Paper/Stone
        # (> TOP_SPEED + margin = 0.65), while calibrated damped Paper glides across effortlessly.
        terrain = _flat_terrain(
            (0, 5, 0, 5, 20.0),
            (28, 35, 28, 35, 0.0),
        )
        ways = Ways(terrain)
        g = Guide(ways, (31.5, 0.0, 31.5))
        p_cost = g.break_count((2.5, 22.0, 2.5), 'Paper', exact=True)
        self.assertEqual(p_cost[0], 0)
        s_cost = g.break_count((2.5, 22.0, 2.5), 'Stone', exact=True)
        # Paper unlocks the drop cleanly via damped air thrust; Stone remains far costlier / unreachable.
        self.assertLess(p_cost[1], s_cost[1])


if __name__ == '__main__':
    unittest.main()
