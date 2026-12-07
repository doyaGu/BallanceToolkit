"""Unit tests for M1 topology DP, mechanism priors, fan blockers, and trafo guards."""

from __future__ import annotations

import sys
import unittest
from pathlib import Path
from types import SimpleNamespace

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from ballance.autoplay.guide import Guide, Ways, _flight_allowed, part_kind
from ballance.autoplay.modules import FanField
from ballance.autoplay.regions import (
    _allowed_from_values,
    analyze_sector,
    default_finish_balls,
    export_edge_costs,
    export_verified_segments,
    plan_level_balls,
    propose_shortcuts,
    rolling_regions,
)
from ballance.autoplay.seek import Seeker
from ballance.autoplay.solve import Leg, Solver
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
        # Final-sector lookup must not eagerly construct _static_ways.
        self.assertNotIn('_static_ways', solver.__dict__)

    def test_plan_level_balls_min_sector_and_scipy_batch_parity(self) -> None:
        # >= 256 nodes to exercise batched SciPy csgraph Dijkstra + C-level forward BFS join path.
        # S1 -> CP1 -> S2 (trafo-free island gap requiring 1 break) -> CP2 -> S3 (fan for Paper) -> PE_Balloon.
        marks = {
            'PC_TwoFlames_01': (4.5, 0.0, 4.5),
            'PC_TwoFlames_02': (44.5, 0.0, 4.5),
            'PE_Balloon_01': (74.5, 10.0, 4.5),
        }
        terrain = _flat_terrain(
            (0, 12, 0, 10, 0.0),   # 120 nodes (CP1)
            (36, 52, 0, 10, 0.0),  # 160 nodes (CP2 + fan foot, disconnected from CP1 -> join needed)
            (56, 78, 0, 10, 10.0), # 220 nodes (PE_Balloon)
            marks=marks,
        )
        self.assertGreaterEqual(len(terrain.layers), 256)
        fan = FanField((46.0, 0.0, 2.0), (50.0, 12.0, 7.0))
        ways = Ways(terrain, fans=[fan])
        goals = ('PC_TwoFlames_01', 'PC_TwoFlames_02', 'PE_Balloon_01')

        full = plan_level_balls(ways, marks, goals, carryover_gap=300.0)
        partial_s2 = plan_level_balls(ways, marks, goals, carryover_gap=300.0, min_sector=2)
        partial_s3 = plan_level_balls(ways, marks, goals, carryover_gap=300.0, min_sector=3)

        self.assertEqual(full.allowed_exit_balls[1], frozenset({'Paper'}))
        self.assertEqual(full.allowed_exit_balls[2], frozenset({'Paper'}))
        self.assertEqual(full.allowed_exit_balls[3], frozenset({'Wood', 'Paper'}))
        # Partial backward DP agrees exactly for every sector >= min_sector and skips earlier ones.
        self.assertNotIn(1, partial_s2.allowed_exit_balls)
        self.assertEqual(partial_s2.allowed_exit_balls[2], full.allowed_exit_balls[2])
        self.assertEqual(partial_s2.allowed_exit_balls[3], full.allowed_exit_balls[3])
        self.assertEqual(partial_s2.tail_value[3], full.tail_value[3])
        self.assertEqual(partial_s3.transitions, {})
        self.assertEqual(partial_s3.allowed_exit_balls, {3: frozenset({'Wood', 'Paper'})})

        # Verify break counts match reference Guide + start_from across every (entry, exit) in S2 & S3.
        for sec_idx in (2, 3):
            cp = marks[goals[sec_idx - 2]]
            st_at = (cp[0], cp[1] + 2.0, cp[2])
            g_at = marks[goals[sec_idx - 1]]
            for xb in ('Wood', 'Paper'):
                for eb in ('Wood', 'Stone', 'Paper'):
                    if eb != xb:
                        continue
                    g_ref = Guide(ways, g_at, goal_balls=frozenset({xb}))
                    brk, rem = g_ref.break_count(st_at, eb, exact=True)
                    if brk >= (1 << 20):
                        g_ref.start_from(st_at, eb)
                        brk, rem = g_ref.break_count(st_at, eb, exact=True)
                    got_brk, got_rem = full.transitions[sec_idx][(eb, xb)]
                    self.assertEqual(got_brk, brk, f'sector={sec_idx} {eb}->{xb}')
                    if brk == 0:
                        self.assertAlmostEqual(got_rem, rem, places=9)


class M3ShortcutsAndRegionsTests(unittest.TestCase):
    def test_rolling_regions_cut_by_foreign_trafo_and_cork_bridge(self) -> None:
        # Straight corridor x=0..24, z=0..3: Paper trafo spans across x=10..13 (TRAFO_REACH=4.3).
        terrain = _flat_terrain((0, 24, 0, 3, 0.0))
        ways = Ways(terrain, trafos={'P_Trafo_Paper_01': (11.5, 2.0, 1.5)})
        regs = rolling_regions(ways)
        # Paper walks straight through the Paper trafo (single SCC).
        self.assertEqual(
            regs.node_region['Paper'][(1, 1, 0)],
            regs.node_region['Paper'][(22, 1, 0)],
        )
        # Wood is severed into two distinct rolling SCCs by the Paper trafo band.
        self.assertNotEqual(
            regs.node_region['Wood'][(1, 1, 0)],
            regs.node_region['Wood'][(22, 1, 0)],
        )
        # Cork bridge severs Stone while leaving Wood in one SCC.
        on_top = {(i, j, 0): 'P_Modul_29_01:P_Modul_29_Platte01' for i in range(10, 14) for j in range(3)}
        w_cork = Ways(terrain, on_top=on_top)
        r_cork = rolling_regions(w_cork)
        self.assertEqual(r_cork.node_region['Wood'][(1, 1, 0)], r_cork.node_region['Wood'][(22, 1, 0)])
        self.assertNotEqual(r_cork.node_region['Stone'][(1, 1, 0)], r_cork.node_region['Stone'][(22, 1, 0)])

    def test_propose_shortcuts_detects_high_drop_and_island_and_seesaw_and_base_step(self) -> None:
        # 1) High-drop cutting a long winding baseline trajectory.
        t_drop = _flat_terrain(
            (0, 6, 0, 6, 20.0),    # high start
            (12, 22, 0, 6, 0.0),   # deep lower deck directly below (reach ~9, fall 20)
        )
        w_drop = Ways(t_drop)
        g_drop = Guide(w_drop, (20.5, 0.0, 2.5))
        # Simulate a long 160u detour route_points that started at (2.5, 22, 2.5) and ended at goal.
        route_drop = [
            ((2.5, 22.0, 2.5), 'Wood'),
            ((2.5, 22.0, 82.5), 'Wood'),
            ((20.5, 2.0, 82.5), 'Wood'),
            ((20.5, 2.0, 2.5), 'Wood'),
        ]
        props_drop = propose_shortcuts(w_drop, g_drop, route_drop, limit=4, min_saved_cost=25.0)
        self.assertTrue(props_drop)
        self.assertEqual(props_drop[0].kind, 'high_drop')
        self.assertGreater(props_drop[0].est_saved_cost, 100.0)

        # 2) Isolated island SCC (>= 4 cells) with no rolling entry from mainline.
        t_isl = _flat_terrain(
            (0, 6, 0, 6, 12.0),    # upper start
            (12, 16, 0, 4, 6.0),   # 16-cell isolated stepping island
            (22, 28, 0, 6, 0.0),   # goal deck
        )
        w_isl = Ways(t_isl)
        g_isl = Guide(w_isl, (25.5, 0.0, 2.5))
        route_isl = [
            ((3.5, 14.0, 2.5), 'Wood'),
            ((3.5, 14.0, 70.0), 'Wood'),
            ((25.5, 2.0, 70.0), 'Wood'),
            ((25.5, 2.0, 2.5), 'Wood'),
        ]
        props_isl = propose_shortcuts(w_isl, g_isl, route_isl, limit=6, min_saved_cost=25.0)
        self.assertTrue(any(p.kind == 'island' for p in props_isl), f'got {props_isl}')

        # 3) Tilted seesaw ramp (P_Modul_30_Wippe) launching onto lower cork bridge deck.
        layers_sw: dict[tuple[int, int], list[float]] = {}
        on_top_sw: dict[tuple[int, int, int], str] = {}
        for i in range(0, 10):
            h = 10.0 + 0.35 * i
            for j in range(0, 4):
                layers_sw[(i, j)] = [h]
                on_top_sw[(i, j, 0)] = 'P_Modul_30_01:P_Modul_30_Wippe01'
        for i in range(18, 28):
            for j in range(0, 4):
                layers_sw[(i, j)] = [4.0]
                on_top_sw[(i, j, 0)] = 'P_Modul_29_01:P_Modul_29_Platte01'
        w_sw = Ways(Terrain(layers_sw, set(), {}, set(), {}), on_top=on_top_sw)
        g_sw = Guide(w_sw, (25.5, 4.0, 1.5))
        route_sw = [
            ((8.5, 15.0, 1.5), 'Wood'),
            ((8.5, 15.0, 75.0), 'Wood'),
            ((25.5, 6.0, 75.0), 'Wood'),
            ((25.5, 6.0, 1.5), 'Wood'),
        ]
        props_sw = propose_shortcuts(w_sw, g_sw, route_sw, limit=6, min_saved_cost=25.0)
        self.assertTrue(any(p.kind == 'seesaw_ramp' for p in props_sw), f'got {props_sw}')

        # 4) Small protruding mechanism ledge (`base_step`: A -> ledge -> B, size=3 so distinct from island>=4).
        t_bs = _flat_terrain(
            (0, 5, 0, 5, 10.0),    # start
            (10, 13, 2, 3, 6.0),   # 3-cell small mechanism base
            (18, 24, 0, 5, 0.0),   # lower target
        )
        w_bs = Ways(
            t_bs,
            in_way={(10, 2, 0): 'P_Modul_01_01:P_Modul_01_Pusher'},
            loose=[('P_Modul_01_Pusher', (11.0, 6.0, 2.5))],
        )
        g_bs = Guide(w_bs, (21.5, 0.0, 2.5))
        route_bs = [
            ((3.5, 12.0, 2.5), 'Wood'),
            ((3.5, 12.0, 75.0), 'Wood'),
            ((21.5, 2.0, 75.0), 'Wood'),
            ((21.5, 2.0, 2.5), 'Wood'),
        ]
        props_bs = propose_shortcuts(w_bs, g_bs, route_bs, limit=8, min_saved_cost=25.0)
        self.assertTrue(any(p.kind == 'base_step' for p in props_bs), f'got {props_bs}')

    def test_try_shortcuts_accepts_only_strictly_faster_and_closes_all_handles(self) -> None:
        live_sims: list[object] = []

        class _FakeSim:
            def __init__(self, state: State) -> None:
                self.state = state
                self.closed = False
                live_sims.append(self)

            def fork(self) -> _FakeSim:
                return _FakeSim(self.state)

            def run(self, cmd: str) -> State:
                if cmd == 'detour':
                    self.state = State(500, 0, 0, False, 'Wood', (2.5, 22.0, 82.5), (0.0, 0.0, 0.0), {}, None)
                elif cmd == 'finish_slow':
                    self.state = State(900, 0, 1, False, 'Wood', (20.5, 2.0, 2.5), (0.0, 0.0, 0.0), {}, None)
                return self.state

            def run_many(self, cmds: list[str]) -> State:
                for c in cmds:
                    self.run(c)
                return self.state

            def close(self) -> None:
                self.closed = True

        class _FakeNode:
            def __init__(self, state: State, sim: _FakeSim, cmd: str, lbl: str) -> None:
                self.parent = SimpleNamespace(parent=None, commands=(), label='start')
                self.state = state
                self.sim = sim
                self.commands = (cmd,)
                self.label = lbl

        class _FakeSeeker:
            def __init__(self, result_node: _FakeNode | None, tries: int = 12) -> None:
                self._res = result_node
                self.tries = tries
                self.closed = False

            def seek(self, _budget: int):
                return self._res

            def sim_of(self, node: _FakeNode) -> _FakeSim:
                assert node.sim is not None
                return node.sim

            def close(self, keep=None) -> None:
                self.closed = True
                if self._res is not None and self._res is not keep and self._res.sim is not None:
                    self._res.sim.close()
                    self._res.sim = None

        terrain = _flat_terrain(
            (0, 6, 0, 6, 20.0),
            (12, 22, 0, 6, 0.0),
            marks={'PC_TwoFlames_01': (20.5, 0.0, 2.5), 'PE_Balloon_01': (20.5, 0.0, 2.5)},
        )
        ways = Ways(terrain)
        solver = Solver.__new__(Solver)
        solver.__dict__['ground'] = terrain
        solver.__dict__['goals'] = ['PC_TwoFlames_01', 'PE_Balloon_01']
        solver.book = None
        solver.log = lambda _msg: None
        solver._bodies = lambda s: s.state
        solver.ways = lambda _st: ways
        solver._sector_goal_balls = lambda _sec: None
        solver._shortcut_reports = []

        root_st = State(100, 0, 0, False, 'Wood', (2.5, 22.0, 2.5), (0.0, 0.0, 0.0), {}, None)
        root_sim = _FakeSim(root_st)
        inc_leg = Leg(1, 'Wood', ['detour', 'finish_slow'], ['go', 'go'], 800, 50, 1.0, 800, 800, 12)

        # Case A: shortcut lands fast (frame 250) and finishes slower than incumbent (frame 895, gain 5 < 15) -> rejected.
        def seeker_slow(_sec, _there, _branch, _n, *, guide=None, objective=None):
            if objective is not None:
                st = State(250, 0, 0, False, 'Wood', (15.5, 2.0, 2.5), (0.0, 0.0, 0.0), {}, None)
                return _FakeSeeker(_FakeNode(st, _FakeSim(st), 'drop', 'shortcut'))
            st = State(895, 0, 1, False, 'Wood', (20.5, 2.0, 2.5), (0.0, 0.0, 0.0), {}, None)
            return _FakeSeeker(_FakeNode(st, _FakeSim(st), 'roll', 'finish'))

        solver._seeker = seeker_slow
        res_slow = solver._try_shortcuts(1, root_sim, inc_leg, limit=1, shorten=False, sure=False)
        self.assertIsNone(res_slow)
        self.assertEqual(solver._shortcut_reports[-1].status, 'slower')
        self.assertTrue(all(s.closed for s in live_sims if s is not root_sim))

        # Case B: shortcut finishes at frame 420 (saved 480 >= 15) -> accepted, all other handles closed.
        def seeker_fast(_sec, _there, _branch, _n, *, guide=None, objective=None):
            if objective is not None:
                st = State(220, 0, 0, False, 'Wood', (15.5, 2.0, 2.5), (0.0, 0.0, 0.0), {}, None)
                return _FakeSeeker(_FakeNode(st, _FakeSim(st), 'drop', 'shortcut'))
            st = State(420, 0, 1, False, 'Wood', (20.5, 2.0, 2.5), (0.0, 0.0, 0.0), {}, None)
            return _FakeSeeker(_FakeNode(st, _FakeSim(st), 'roll', 'finish'))

        solver._seeker = seeker_fast
        res_fast = solver._try_shortcuts(1, root_sim, inc_leg, limit=1, shorten=False, sure=False)
        self.assertIsNotNone(res_fast)
        win_leg, win_sim = res_fast
        self.assertEqual(win_leg.frames, 320)
        self.assertEqual(win_leg.commands, ['drop', 'roll'])
        self.assertEqual(solver._shortcut_reports[-1].status, 'won')
        self.assertEqual(solver._shortcut_reports[-1].saved_frames, 480)
        self.assertFalse(win_sim.closed)
        self.assertTrue(all(s.closed for s in live_sims if s not in (root_sim, win_sim)))
        win_sim.close()

        # Case C: limit=0 performs zero work.
        called = False

        def fail_seeker(*_a, **_kw):
            nonlocal called
            called = True
            raise AssertionError('must not run')

        solver._seeker = fail_seeker
        self.assertIsNone(solver._try_shortcuts(1, root_sim, inc_leg, limit=0))
        self.assertFalse(called)
        root_sim.close()


class M4DiagnosticsAndExportTests(unittest.TestCase):
    def test_analyze_sector_counterfactual_needed_bypassable_unused_and_without(self) -> None:
        # Start (x=1,z=1) -> Paper trafo (x=3) -> required bridge (x=7..10) + optional bypass (x=7..10, z=4..6)?
        # Split into:
        #   - M_req (x=6..10, z=0..3): only bridge to reach fan platform (needed!)
        #   - M_opt (x=14..17, z=0..2): direct push on fan deck, bypassed via z=2..5 (used_bypassable!)
        #   - M_unused (x=1, z=10): off-route disconnected pusher (unused!)
        #   - P_Trafo_Paper_01 (x=3): needed for fan lift to goal at y=10!
        terrain = _flat_terrain(
            (0, 6, 0, 3, 0.0),
            (6, 26, 0, 3, 0.0),     # M_req 20-cell bridge (cannot flat-jump across)
            (26, 38, 0, 5, 0.0),    # fan deck with bypass lane at z=3..4
            (42, 48, 0, 5, 10.0),   # elevated goal deck (Paper fan required)
            (0, 3, 10, 13, 0.0),    # off-route bay for M_unused
        )
        on_top = {
            (i, j, 0): 'P_Modul_29_01:P_Modul_29_Platte01' for i in range(6, 26) for j in range(3)
        }
        in_way = {
            (30, 1, 0): 'P_Modul_01_01:P_Modul_01_Pusher',
            (1, 11, 0): 'P_Modul_01_99:P_Modul_01_Pusher',
        }
        fan = FanField((33.0, 0.0, 1.0), (37.0, 12.0, 4.0))
        trafos = {'P_Trafo_Paper_01': (3.5, 2.0, 1.5)}
        ways = Ways(terrain, fans=[fan], trafos=trafos, in_way=in_way, on_top=on_top)

        rep = analyze_sector(ways, (1.5, 2.0, 1.5), 'Wood', (45.5, 10.0, 2.5), sector=1)
        self.assertTrue(rep.reachable)
        self.assertEqual(rep.breaks_count, 0)
        by_name = {m.name: m for m in rep.mechanisms}
        self.assertEqual(by_name['P_Modul_29_01'].status, 'needed')
        self.assertEqual(by_name['P_Trafo_Paper_01'].status, 'needed')
        self.assertEqual(by_name['P_Modul_01_99'].status, 'unused')

        # Counterfactual --without P_Trafo_Paper_01 must introduce a break before the fan lift.
        cf_rep = analyze_sector(
            ways, (1.5, 2.0, 1.5), 'Wood', (45.5, 10.0, 2.5),
            sector=1, without=('P_Trafo_Paper_01',), evaluate_mechanisms=False,
        )
        self.assertGreaterEqual(cf_rep.breaks_count, 1)
        self.assertTrue(cf_rep.breaks)
        self.assertGreater(cf_rep.breaks[0].delta_y, 5.0)

        # Used-bypassable check: place a cheap ride plank right on the shortest line with parallel lane.
        t_byp = _flat_terrain((0, 16, 0, 5, 0.0))
        ot_byp = {(i, 2, 0): 'P_Modul_29_02:P_Modul_29_Platte01' for i in range(6, 10)}
        w_byp = Ways(t_byp, on_top=ot_byp)
        r_byp = analyze_sector(w_byp, (1.5, 2.0, 2.5), 'Wood', (14.5, 0.0, 2.5), sector=1)
        byp_map = {m.name: m for m in r_byp.mechanisms}
        self.assertEqual(byp_map['P_Modul_29_02'].status, 'used_bypassable')
        # JSON dict serialization is complete and finite.
        doc = rep.to_dict()
        self.assertEqual(doc['sector'], 1)
        self.assertIn('mechanisms', doc)
        self.assertIn('regions', doc)

    def test_export_verified_segments_and_edge_costs_schema_and_keys(self) -> None:
        cmds = ['steer 100 0 10,0', 'steer 80 0 20,0', 'steer 90 0 30,0', 'steer 90 0 30,0']
        lbls = ['go', 'switch to paper', 'deep flight', 'deep flight']
        states = [
            State(360, 0, 0, False, 'Wood', (0.2, 10.0, 0.1), (0.0, 0.0, 0.0), {}, None),
            State(460, 0, 0, False, 'Wood', (10.4, 10.0, 0.0), (0.4, 0.0, 0.0), {}, None),
            State(540, 0, 0, False, 'Paper', (20.1, 10.0, 0.0), (0.3, 0.0, 0.0), {}, None),
            State(630, 0, 1, False, 'Paper', (30.2, 2.0, 0.0), (0.2, -0.3, 0.0), {}, None),
            State(720, 0, 1, True, 'Paper', (30.2, 2.0, 0.0), (0.0, 0.0, 0.0), {}, None),
        ]
        seg_doc = export_verified_segments(
            1, cmds, states,
            labels_list=lbls, leg_meta=[(1, 3, 12), (2, 1, 11)], first_sector=1,
        )
        self.assertEqual(seg_doc['schema_version'], 1)
        self.assertEqual(seg_doc['provenance'], 'measured')
        self.assertEqual(seg_doc['total_frames'], 720)
        segs = seg_doc['segments']
        self.assertEqual([s['motion'] for s in segs], ['roll', 'switch', 'flight', 'flight'])
        self.assertIn('trafo:Wood->Paper', segs[1]['events'])
        self.assertIn('checkpoint:1', segs[2]['events'])
        self.assertIn('finish', segs[3]['events'])
        self.assertEqual(segs[0]['sure'], 12)
        self.assertEqual(segs[3]['sure'], 11)

        cost_doc = export_edge_costs(seg_doc)
        self.assertEqual(cost_doc['schema_version'], 1)
        self.assertIn('L01/S1/roll/W/(0,10,0)->(10,10,0)', cost_doc['edges'])
        self.assertIn('L01/S1/flight/P/(20,10,0)->(30,2,0)', cost_doc['edges'])
        self.assertEqual(cost_doc['edges']['L01/S1/roll/W/(0,10,0)->(10,10,0)']['frames'], 100)

    def test_cli_parsers_for_shortcuts_exports_and_analyze(self) -> None:
        import importlib.util

        root = Path(__file__).resolve().parents[1]
        for mod_name, rel in (
            ('seek_cli', 'scripts/ballance_seek_level.py'),
            ('analyze_cli', 'scripts/ballance_analyze_level.py'),
        ):
            spec = importlib.util.spec_from_file_location(mod_name, root / rel)
            assert spec is not None and spec.loader is not None
            mod = importlib.util.module_from_spec(spec)
            spec.loader.exec_module(mod)
            if mod_name == 'seek_cli':
                a_def = mod._parse_args(['1', '--game', '/g', '--work', '/w'])
                self.assertEqual(a_def.shortcuts, 0)
                self.assertIsNone(a_def.export_segments)
                a_best = mod._parse_args(['1', '--game', '/g', '--work', '/w', '--best'])
                self.assertEqual(a_best.shortcuts, 4)
                a_ovr = mod._parse_args([
                    '1', '--game', '/g', '--work', '/w', '--best', '--shortcuts', '2',
                    '--export-segments', '/tmp/s.json', '--export-costs', '/tmp/c.json',
                ])
                self.assertEqual(a_ovr.shortcuts, 2)
                self.assertEqual(a_ovr.export_segments, Path('/tmp/s.json'))
                self.assertEqual(a_ovr.export_costs, Path('/tmp/c.json'))
            else:
                aa = mod._parse_args([
                    '2', '--game', '/g', '--sector', '3',
                    '--without', 'P_Trafo_Paper_01', '--lock', 'P_Modul_01_01',
                    '--json', '/tmp/out.json',
                ])
                self.assertEqual(aa.sector, '3')
                self.assertEqual(aa.without, ['P_Trafo_Paper_01'])
                self.assertEqual(aa.lock, ['P_Modul_01_01'])
                self.assertEqual(aa.json, Path('/tmp/out.json'))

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
