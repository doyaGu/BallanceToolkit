"""Unit tests for M1 topology DP, mechanism priors, fan blockers, and trafo guards."""

from __future__ import annotations

import sys
import unittest
from pathlib import Path
from types import SimpleNamespace

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from ballance.autoplay.guide import Guide, Ways, _flight_allowed, part_kind
from ballance.autoplay.modules import FanField
from ballance.autoplay.regions import _allowed_from_values, default_finish_balls, plan_level_balls
from ballance.autoplay.seek import Seeker
from ballance.autoplay.solve import Solver
from ballance.autoplay.terrain import Terrain
from ballance.game.catalog import mechanism_step_penalty
from ballance.runtime.control import State


def _flat_terrain(*boxes: tuple[int, int, int, int, float], marks: dict | None = None) -> Terrain:
    layers: dict[tuple[int, int], list[float]] = {}
    for x0, x1, z0, z1, h in boxes:
        for i in range(x0, x1):
            for j in range(z0, z1):
                hs = layers.setdefault((i, j), [])
                if h not in hs:
                    hs.append(h)
                    hs.sort()
    return Terrain(layers, set(), {}, set(), dict(marks or {}))


class MechanismPriorsAndTrafoTests(unittest.TestCase):
    def test_part_kind_preserves_bare_modul_number(self) -> None:
        self.assertEqual(part_kind('P_Modul_41_01:P_Modul_41'), 'P_Modul_41')
        self.assertEqual(part_kind('P_Modul_41_02:P_Modul_41_03'), 'P_Modul_41')
        self.assertEqual(part_kind('P_Modul_29_01:P_Modul_29_Platte07'), 'P_Modul_29_Platte')
        self.assertEqual(part_kind('P_Box_01:P_Box_MF'), 'P_Box_MF')

    def test_mechanism_step_penalty_from_spec(self) -> None:
        self.assertGreaterEqual(mechanism_step_penalty('ride', 'P_Modul_29_Platte', 'Stone'), 1000.0)
        self.assertEqual(mechanism_step_penalty('ride', 'P_Modul_29_Platte', 'Wood'), 0.0)
        self.assertEqual(mechanism_step_penalty('ride', 'P_Modul_29_Platte', 'Paper'), 0.0)
        self.assertGreaterEqual(mechanism_step_penalty('ride', 'P_Modul_41', 'Stone'), 1000.0)
        self.assertGreater(mechanism_step_penalty('ride', 'P_Modul_41', 'Wood'), 0.0)
        self.assertEqual(mechanism_step_penalty('ride', 'P_Modul_41', 'Paper'), 0.0)
        self.assertGreaterEqual(mechanism_step_penalty('push', 'P_Modul_01_Pusher', 'Paper'), 500.0)
        self.assertEqual(mechanism_step_penalty('push', 'P_Modul_01_Pusher', 'Stone'), 0.0)
        self.assertGreaterEqual(mechanism_step_penalty('push', 'P_Box_MF', 'Paper'), 500.0)

    def test_stone_avoids_cork_bridge_when_wood_trafo_detour_exists(self) -> None:
        # Main straight corridor has a cork bridge (x=10..15); side bay at z=6..10 has Wood trafo.
        terrain = _flat_terrain((0, 22, 0, 4, 0.0), (2, 8, 4, 10, 0.0))
        on_top = {(i, j, 0): 'P_Modul_29_01:P_Modul_29_Platte01' for i in range(10, 15) for j in range(4)}
        trafos = {'P_Trafo_Wood_01': (5.5, 2.0, 8.5)}
        ways = Ways(terrain, trafos=trafos, on_top=on_top)
        g = Guide(ways, (20.5, 0.0, 1.5))
        steps = g.steps((1.5, 2.0, 1.5), 'Stone', 200.0)
        self.assertTrue(steps)
        # Stone detours to Wood trafo rather than breaking P_Modul_29 cork bridge.
        self.assertEqual(steps[-1][2], 'Wood')

    def test_blocked_fan_lift_clears_when_box_moves_away(self) -> None:
        terrain = _flat_terrain((0, 6, 0, 6, 0.0), (10, 16, 0, 6, 10.0))
        fan = FanField((1.0, 0.0, 1.0), (5.0, 12.0, 5.0))
        in_way = {(i, j, 0): 'P_Box_01:P_Box_MF' for i in range(6) for j in range(6)}
        blocked_ways = Ways(terrain, fans=[fan], in_way=in_way)
        g_blocked = Guide(blocked_ways, (13.5, 10.0, 2.5))
        cost_blocked = g_blocked.remaining((2.5, 2.0, 2.5), 'Paper')
        self.assertGreater(cost_blocked, 3000.0)

        # Removing the box via with_parts restores the normal lift edge cost.
        cleared_ways = blocked_ways.with_parts({'P_Box_01:P_Box_MF'}, [])
        g_open = Guide(cleared_ways, (13.5, 10.0, 2.5))
        cost_open = g_open.remaining((2.5, 2.0, 2.5), 'Paper')
        self.assertLess(cost_open, 100.0)

        # Incremental _init_from_base must also detect box added onto a clean base fan.
        base_ways = Ways(terrain, fans=[fan])
        inc_blocked = Ways(terrain, fans=[fan], in_way=in_way, base_ways=base_ways)
        self.assertGreater(
            Guide(inc_blocked, (13.5, 10.0, 2.5)).remaining((2.5, 2.0, 2.5), 'Paper'),
            3000.0,
        )

    def test_long_drop_flight_through_foreign_trafo_is_filtered(self) -> None:
        # 50-cell / 120-drop damped glide: place a Paper trafo squarely on Wood's sampled damped arc
        # so Wood cannot preserve identity across it while Paper still glides through cleanly.
        from ballance.autoplay.ballistics import BALL_FLIGHT_PARAMS, damped_arc_points, required_launch_speed
        import numpy as np

        terrain = _flat_terrain((0, 6, 0, 6, 120.0), (54, 62, 0, 6, 0.0))
        w_plain = Ways(terrain)
        wood_edges = [
            (u, v) for u, v in w_plain.flights
            if (u, v, 'Wood') in w_plain.flight_conditions_ball and v[0] >= 54
        ]
        self.assertTrue(wood_edges)
        u, v = wood_edges[0]
        p0, p1 = w_plain.place(u), w_plain.place(v)
        w_params = BALL_FLIGHT_PARAMS['Wood']
        vr, ta = required_launch_speed(
            np.array([((p1[0] - p0[0]) ** 2 + (p1[2] - p0[2]) ** 2) ** 0.5]),
            np.array([p0[1] - p1[1]]),
            0.0,
            np.array([p1[0] - p0[0]]),
            np.array([p1[2] - p0[2]]),
            w_params,
            sag=1.0,
            thrust_scale=0.85,
        )
        xs, ys, zs = damped_arc_points(
            p0[0], p0[1], p0[2], p1[0], p1[2], float(vr[0]), 0.0, float(ta[0]),
            w_params, samples=5, thrust_scale=0.85,
        )
        mid = (float(xs[2]), float(ys[2]) + 2.0, float(zs[2]))
        ways = Ways(terrain, trafos={'P_Trafo_Paper_01': mid})
        self.assertNotIn((u, v, 'Wood'), ways.flight_conditions_ball)
        self.assertTrue(_flight_allowed('Paper', ('flight', 0.4, 5, 'Paper')))
        self.assertFalse(_flight_allowed('Wood', ('flight', 0.4, 5, 'Paper')))

    def test_join_prefers_unknown_link_not_crossing_foreign_trafo(self) -> None:
        # Two disconnected strips: shortest gap (x=5..18 at z=2, d=13) crosses Paper trafo at (12, 2, 2);
        # dodging around z>=10 or using the z=16 strip stays outside TRAFO_REACH=4.3.
        terrain = _flat_terrain(
            (0, 6, 0, 20, 0.0),
            (18, 24, 0, 4, 0.0),
            (20, 24, 15, 20, 0.0),
            (22, 24, 0, 20, 0.0),
        )
        trafos = {'P_Trafo_Paper_01': (12.0, 2.0, 2.0)}
        ways = Ways(terrain, trafos=trafos)
        g = Guide(ways, (23.5, 0.0, 2.5))
        g.start_from((1.5, 2.0, 2.5), 'Wood')
        steps = g.steps((1.5, 2.0, 2.5), 'Wood', 200.0)
        unk = [s for s in steps if ways.kinds[s[3]][0] == 'unknown']
        self.assertEqual(len(unk), 1)
        pu, pv = ways.place(unk[0][0]), ways.place(unk[0][1])
        # Must NOT pick the direct z=0..3 bridge right through the Paper trafo.
        self.assertGreaterEqual(unk[0][0][1], 8)
        # Verify the chosen unknown segment stays outside TRAFO_REACH=4.3 from (12, 2, 2).
        abx, abz = pv[0] - pu[0], pv[2] - pu[2]
        t = max(0.0, min(1.0, ((12.0 - pu[0]) * abx + (2.0 - pu[2]) * abz) / (abx * abx + abz * abz)))
        dist_xz = ((pu[0] + t * abx - 12.0) ** 2 + (pu[2] + t * abz - 2.0) ** 2) ** 0.5
        self.assertGreaterEqual(dist_xz, 4.3)


class CrossSectorBallDPTests(unittest.TestCase):
    def test_two_sector_lookahead_propagates_paper_through_trafo_free_middle_sector(self) -> None:
        # S1: [0..8] @ y=6 (with Paper trafo at x=3.5) one-way drop -> CP1 at x=11 @ y=0
        # S2: [10..24] @ y=0 (NO trafos reachable!) -> CP2 at x=23 @ y=0
        # S3: [22..28] @ y=0 + fan -> [32..40] @ y=10 -> PE_Balloon at x=38 (needs Paper!)
        marks = {
            'PC_TwoFlames_01': (11.5, 0.0, 2.5),
            'PC_TwoFlames_02': (23.5, 0.0, 2.5),
            'PE_Balloon_01': (38.5, 10.0, 2.5),
        }
        terrain = _flat_terrain(
            (0, 8, 0, 6, 6.0),
            (10, 28, 0, 6, 0.0),
            (32, 41, 0, 6, 10.0),
            marks=marks,
        )
        fan = FanField((23.0, 0.0, 1.0), (27.0, 12.0, 5.0))
        ways = Ways(terrain, fans=[fan], trafos={'P_Trafo_Paper_01': (3.5, 8.0, 2.5)})
        goals = ('PC_TwoFlames_01', 'PC_TwoFlames_02', 'PE_Balloon_01')
        plan = plan_level_balls(ways, marks, goals, carryover_gap=300.0)
        # S3 requires Paper (0 breaks via fan vs >=1 break for Wood/Stone).
        # Because S2 cannot walk back up to S1's Paper trafo, S1 exit MUST also narrow to {'Paper'}!
        self.assertEqual(plan.allowed_exit_balls[1], frozenset({'Paper'}))
        self.assertEqual(plan.allowed_exit_balls[2], frozenset({'Paper'}))
        self.assertEqual(plan.allowed_exit_balls[3], frozenset({'Wood', 'Paper'}))

    def test_finish_balloon_forbids_stone_and_falls_back_when_only_stone_reaches(self) -> None:
        self.assertEqual(default_finish_balls(['PE_Balloon_01']), frozenset({'Wood', 'Paper'}))
        self.assertIsNone(default_finish_balls(['PC_TwoFlames_01']))

        marks = {'PE_Balloon_01': (18.5, 0.0, 2.5)}
        terrain = _flat_terrain((0, 20, 0, 5, 0.0), marks=marks)

        # Seeker._arrived rejects Stone on PE_Balloon when goal_balls forbids Stone.
        g_restricted = Guide(
            Ways(terrain), (18.5, 0.0, 2.5), goal_balls=frozenset({'Wood', 'Paper'}),
        )
        seeker = Seeker.__new__(Seeker)
        seeker.objective = None
        seeker.base = g_restricted
        seeker.root = SimpleNamespace(
            state=State(0, 0, 0, False, 'Stone', (1.5, 2.0, 2.5), (0.0, 0.0, 0.0), {}, None),
        )
        self.assertFalse(seeker._arrived(
            State(50, 0, 0, True, 'Stone', (18.5, 2.0, 2.5), (0.0, 0.0, 0.0), {}, None),
        ))
        self.assertTrue(seeker._arrived(
            State(50, 0, 0, True, 'Wood', (18.5, 2.0, 2.5), (0.0, 0.0, 0.0), {}, None),
        ))

        # Solver.guide falls back cleanly to unrestricted Guide when no Wood/Paper trafo exists.
        solver = Solver.__new__(Solver)
        solver.__dict__['ground'] = terrain
        solver.__dict__['fans'] = []
        solver.__dict__['trafos'] = {}
        solver.__dict__['goals'] = ['PE_Balloon_01']
        solver.book = None
        solver._ways = {}
        solver._regular_ways = {}
        solver._terrain_search = True
        st_stone = State(0, 0, 0, False, 'Stone', (1.5, 2.0, 2.5), (0.0, 0.0, 0.0), {}, None)
        solver.ways = lambda _s: Ways(terrain)
        guide_fb = solver.guide(1, st_stone)
        self.assertIsNone(guide_fb.goal_balls)
        self.assertLess(guide_fb.remaining(st_stone.at, 'Stone'), 100.0)

    def test_joined_synthetic_cost_gap_does_not_hard_ban_reachable_balls(self) -> None:
        # Mirrors L08 S3/S4: every ball kind has 2 synthetic _join() breaks with >300 cost noise.
        noisy = {'Wood': (2, 2113.0), 'Stone': (2, 1626.0), 'Paper': (2, 2098.0)}
        self.assertIsNone(_allowed_from_values(noisy, carryover_gap=300.0, join_break_slack=1))
        # Genuine hard infeasibility (mirrors L09 S5 Stone=INF on PE_Balloon) STILL bans Stone.
        hard_inf = {'Wood': (1, 1451.0), 'Stone': (1 << 20, float('inf')), 'Paper': (1, 1451.0)}
        self.assertEqual(
            _allowed_from_values(hard_inf, carryover_gap=300.0, join_break_slack=1),
            frozenset({'Wood', 'Paper'}),
        )
        # Immediate next sector 0-break real cost gap (mirrors L08 S2 W/P=448 vs S=887) still applies.
        self.assertEqual(
            _allowed_from_values(
                {'Wood': (3, 3007.0), 'Stone': (3, 3446.0), 'Paper': (3, 3007.0)},
                carryover_gap=300.0,
                join_break_slack=1,
                immediate_zero_break={'Wood': 448.0, 'Stone': 887.0, 'Paper': 448.0},
            ),
            frozenset({'Wood', 'Paper'}),
        )


if __name__ == '__main__':
    unittest.main()
