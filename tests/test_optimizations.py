"""Regression and determinism tests for ballance runtime & solver optimizations.

Covers:
1. Bit-exact `space._rest_span` / `space.rests` / `space.room` parity against the
   unfused mirrored reference formula, plus degenerate zero-touch triangle safety.
2. Filtered `_body_frames` CSV streaming parity and parallel `_scan_episode`
   submission-ordered merge determinism in `verify.anti_cheese`.
3. `Solver` multi-sector `at_checkpoint` handoff in `sector_and_authored_goals` mode,
   `TerrainPlanner` cached-ground reuse, `GoalPlan.beam_width` validation, and immediate
   visited/over-frame child handle closing in `objectives.search_goal`.
4. Live retail Level 1 `fuzz_anti_cheese` `workers=1` vs `workers=4` identical clean
   and breach verdicts.
"""

from __future__ import annotations

from contextlib import contextmanager
import csv
import os
from pathlib import Path
import sys
import tempfile
import time
from typing import Any
import unittest
from unittest import mock

import numpy as np

REPO_ROOT = Path(__file__).resolve().parents[3]
APP_ROOT = Path(__file__).resolve().parents[1]
if str(APP_ROOT) not in sys.path:
    sys.path.insert(0, str(APP_ROOT))

from ballance.autoplay import solve, space  # noqa: E402
from ballance.autoplay.objectives import GoalPlan, SemanticSubgoal, TerrainPlanner, search_goal  # noqa: E402
from ballance.autoplay.solve import Leg, Solver  # noqa: E402
from ballance.autoplay.terrain import Terrain  # noqa: E402
from ballance.core.nmo import Nmo  # noqa: E402
from ballance.runtime.control import State, supports_checkpoint_pool  # noqa: E402
from ballance.verify import anti_cheese, semantic_solver  # noqa: E402
from ballance.verify.anti_cheese import AntiCheeseInvariant, fuzz_anti_cheese  # noqa: E402

NMO_BIN = os.environ.get('NMO_TEST_CLI')
GAME_DIR = os.environ.get('BALLANCE_GAME_DIR')


def _live_ready() -> bool:
    return bool(
        NMO_BIN
        and GAME_DIR
        and Path(NMO_BIN).is_file()
        and (Path(GAME_DIR) / '3D Entities' / 'Level' / 'Level_01.NMO').is_file()
    )


def _reference_rest(tri: np.ndarray, x: np.ndarray, z: np.ndarray, r: float):
    """Exact pre-fusion reference formula for single-direction sphere rest."""
    a, b, c = tri[:, 0], tri[:, 1], tri[:, 2]
    best = np.full(len(tri), -np.inf)
    facing = np.zeros(len(tri))
    with np.errstate(divide='ignore', invalid='ignore'):
        n = np.cross(b - a, c - a)
        length = np.linalg.norm(n, axis=1)
        n = n / length[:, None]
        n = np.where((n[:, 1] < 0)[:, None], -n, n)
        qx, qz = x - r * n[:, 0], z - r * n[:, 2]
        d = (b[:, 0] - a[:, 0]) * (c[:, 2] - a[:, 2]) - (c[:, 0] - a[:, 0]) * (b[:, 2] - a[:, 2])
        u = ((qx - a[:, 0]) * (c[:, 2] - a[:, 2]) - (c[:, 0] - a[:, 0]) * (qz - a[:, 2])) / d
        v = ((b[:, 0] - a[:, 0]) * (qz - a[:, 2]) - (qx - a[:, 0]) * (b[:, 2] - a[:, 2])) / d
        on = (length > 1e-9) & (n[:, 1] > 1e-3) & (u >= -1e-6) & (v >= -1e-6) & (u + v <= 1 + 1e-6)
        y = a[:, 1] + u * (b[:, 1] - a[:, 1]) + v * (c[:, 1] - a[:, 1]) + r * n[:, 1]
        best = np.where(on, y, best)
        facing = np.where(on, n[:, 1], facing)
        for p, q in ((a, b), (b, c), (c, a)):
            e = q - p
            l2 = (e * e).sum(axis=1)
            wx, wz = x - p[:, 0], z - p[:, 2]
            along = wx * e[:, 0] + wz * e[:, 2]
            k2 = 1.0 - e[:, 1] ** 2 / l2
            k1 = -2.0 * along * e[:, 1] / l2
            k0 = wx * wx + wz * wz - along * along / l2 - r * r
            root = k1 * k1 - 4.0 * k2 * k0
            up = (-k1 + np.sqrt(root)) / (2.0 * k2)
            t = (along + up * e[:, 1]) / l2
            on = (l2 > 1e-12) & (k2 > 1e-9) & (root >= 0) & (t >= 0) & (t <= 1)
            y = p[:, 1] + up
            higher = on & (y > best)
            best = np.where(higher, y, best)
            facing = np.where(higher, 0.0, facing)
        for p in (a, b, c):
            d2 = (x - p[:, 0]) ** 2 + (z - p[:, 2]) ** 2
            y = p[:, 1] + np.sqrt(r * r - d2)
            higher = (d2 <= r * r) & (y > best)
            best = np.where(higher, y, best)
            facing = np.where(higher, 0.0, facing)
    return best, facing


def _state(
    frame: int,
    *,
    at: tuple[float, float, float] = (0.0, 0.5, 0.0),
    ball: str = 'Wood',
    checkpoints: int = 0,
    deaths: int = 0,
    finished: bool = False,
) -> State:
    return State(
        frame=frame,
        ball=ball,
        deaths=deaths,
        checkpoints=checkpoints,
        finished=finished,
        at=at,
        velocity=(0.0, 0.0, 0.0),
        bodies={},
        next=None,
    )


class SpaceOptimizationUnitTests(unittest.TestCase):
    def test_rest_span_matches_reference_mirror_formula_bit_exact(self) -> None:
        tris = np.asarray(
            [
                # Flat floor
                [(0.0, 0.0, 0.0), (6.0, 0.0, 0.0), (0.0, 0.0, 6.0)],
                # Inverted-winding ceiling overhang
                [(0.0, 5.0, 0.0), (0.0, 5.0, 6.0), (6.0, 5.0, 0.0)],
                # GPT 0.77 threshold slope
                [(0.0, 0.0, 0.0), (1.0, 0.8286283612251282, 0.0), (0.0, 0.0, 12.0)],
                # Steep wall / ramp
                [(2.0, 0.0, 1.0), (3.0, 3.5, 2.0), (2.2, 1.0, 5.0)],
                # Narrow tilted rail strip
                [(1.0, 1.2, 0.5), (1.3, 1.4, 5.5), (1.1, 1.0, 5.5)],
                # Degenerate zero-area triangle
                [(4.0, 1.0, 4.0), (4.0, 1.0, 4.0), (4.0, 1.0, 4.0)],
            ],
            dtype=np.float64,
        )
        xs = np.linspace(-2.5, 8.5, 23)
        zs = np.linspace(-2.5, 13.5, 33)
        gx, gz = np.meshgrid(xs, zs, indexing='ij')
        px = np.tile(gx.ravel(), len(tris))
        pz = np.tile(gz.ravel(), len(tris))
        tri_rep = np.repeat(tris, gx.size, axis=0)

        top_new, under_new, facing_new = space._rest_span(tri_rep, px, pz, space.RADIUS)
        top_ref, facing_ref = _reference_rest(tri_rep, px, pz, space.RADIUS)
        under_ref = -_reference_rest(tri_rep * np.array([1.0, -1.0, 1.0]), px, pz, space.RADIUS)[0]

        np.testing.assert_array_equal(top_new, top_ref)
        np.testing.assert_array_equal(under_new, under_ref)
        np.testing.assert_array_equal(facing_new, facing_ref)

    def test_rests_and_room_handle_degenerate_and_empty_triangles(self) -> None:
        degen = np.asarray(
            [[(0.0, 0.0, 0.0), (0.0, 0.0, 0.0), (0.0, 0.0, 0.0)]],
            dtype=np.float64,
        )
        # Degenerate point at (0,0,0) lies > RADIUS away from all cell centers when radius=0.1
        i, j, h, on, low = space.rests(degen, radius=0.1, with_spans=True)
        self.assertEqual(len(i), 0)
        self.assertEqual(len(j), 0)
        self.assertEqual(len(h), 0)
        self.assertEqual(len(on), 0)
        self.assertEqual(len(low), 0)

        self.assertEqual(space.room(np.zeros((0, 3, 3), dtype=np.float64)), {})


class AntiCheeseOptimizationUnitTests(unittest.TestCase):
    def test_body_frames_filtered_vs_unfiltered_parity(self) -> None:
        rows = [
            ('frame', 'id', 'name', 'm12', 'm13', 'm14'),
            ('10', '1', 'Floor_01', '0.0', '0.0', '0.0'),
            ('10', '2', 'Ball_Wood', '1.0', '2.0', '3.0'),
            ('10', '3', 'P_Box_MF001', '4.0', '0.5', '5.0'),
            ('20', '1', 'Floor_01', '0.0', '0.0', '0.0'),
            ('20', '2', 'Ball_Wood', '2.0', '2.0', '3.0'),
            ('20', '3', 'P_Box_MF001', '4.5', '0.5', '5.0'),
            ('20', '4', 'P_Box_Custom', '8.0', '0.5', '1.0'),
            # Frame 21 has only noise — filtered view MUST still yield (21, {})!
            ('21', '1', 'Floor_01', '0.0', '0.0', '0.0'),
            ('22', '2', 'Ball_Stone', '3.0', '2.0', '3.0'),
        ]
        with tempfile.TemporaryDirectory(prefix='ac-csv-') as td:
            csv_path = Path(td) / 'physics.csv'
            with csv_path.open('w', encoding='utf-8', newline='') as f:
                csv.writer(f).writerows(rows)

            full = list(anti_cheese._body_frames(csv_path))
            self.assertEqual([fr for fr, _ in full], [10, 20, 21, 22])
            self.assertIn(1, full[0][1])

            wanted = frozenset({'Ball_Wood', 'Ball_Stone', 'P_Box_Custom'})
            filtered = list(
                anti_cheese._body_frames(
                    csv_path,
                    wanted_names=wanted,
                    match_generic_boxes=True,
                    min_frame=20,
                )
            )
            self.assertEqual([fr for fr, _ in filtered], [20, 21, 22])
            self.assertEqual(set(filtered[0][1].keys()), {2, 3, 4})
            self.assertEqual(filtered[0][1][2], ('Ball_Wood', (2.0, 2.0, 3.0)))
            self.assertEqual(filtered[0][1][3], ('P_Box_MF001', (4.5, 0.5, 5.0)))
            self.assertEqual(filtered[0][1][4], ('P_Box_Custom', (8.0, 0.5, 1.0)))
            self.assertEqual(filtered[1], (21, {}))
            self.assertEqual(filtered[2][1], {2: ('Ball_Stone', (3.0, 2.0, 3.0))})

    def test_parallel_scan_merges_in_deterministic_submission_order(self) -> None:
        inv = AntiCheeseInvariant(
            'fz', 'forbidden_zone', box=(10.0, 20.0, -2.0, 4.0, -5.0, 5.0)
        )
        root_state = _state(360, at=(0.0, 0.5, 0.0))

        class _FakeClient:
            peak_rss = 1024

            def request(self, op: str, **kwargs: Any) -> dict[str, Any]:
                if op == 'submit_batch':
                    return {
                        'jobs': [{'job': idx + 1} for idx in range(len(kwargs['items']))]
                    }
                if op == 'wait_any':
                    # Return pool jobs out of order (highest job id first)
                    return {
                        'results': [
                            {
                                'job': jid,
                                'ok': True,
                                'state': {
                                    'frame': 390,
                                    'gameplay': {'deaths': 0, 'checkpoints': 0, 'finished': False},
                                    'ball': {
                                        'name': 'Ball_Wood',
                                        'position': [15.0, 0.5, 0.0],
                                        'velocity': [0.0, 0.0, 0.0],
                                    },
                                },
                            }
                            for jid in reversed(kwargs['jobs'])
                        ]
                    }
                if op == 'release':
                    return {'ok': True}
                raise AssertionError(f'unexpected op: {op}')

        @contextmanager
        def _open_fake(*_a: Any, **_k: Any):
            yield _FakeClient(), 1, root_state, []

        def _slow_scan(_run_input: Any, _nmo: Any, cmds: Any, _setup: Any, _rules: Any):
            # Make episode 0 (steer mode 0) finish MUCH later than episodes 1..3!
            if cmds and cmds[0].startswith('steer '):
                time.sleep(0.06)
                frame = 371
            else:
                frame = 385
            return (
                _state(390, at=(15.0, 0.5, 0.0)),
                {'invariant_id': 'fz', 'kind': 'forbidden_zone', 'frame': frame, 'command_index': 0},
            )

        with tempfile.TemporaryDirectory(prefix='ac-order-') as td:
            fake_lvl = Path(td) / 'fake.nmo'
            fake_lvl.write_bytes(b'NMO')
            nmo = Nmo(sys.executable)

            with (
                mock.patch('ballance.runtime.control.supports_checkpoint_pool', return_value=True),
                mock.patch.object(anti_cheese, 'open_level_pool', side_effect=_open_fake),
                mock.patch.object(anti_cheese, '_scan_episode', side_effect=_slow_scan),
                mock.patch.object(
                    anti_cheese,
                    '_confirm_breach_fresh_world',
                    side_effect=lambda *_a, **_k: {
                        'invariant_id': 'fz',
                        'kind': 'forbidden_zone',
                        'frame': 371,
                        'command_index': 0,
                    },
                ),
            ):
                res = fuzz_anti_cheese(
                    fake_lvl,
                    nmo,
                    Path(td),
                    invariants=[inv],
                    seed=1,
                    episodes=4,
                    steps_per_episode=2,
                    workers=4,
                    stop_on_first_breach=True,
                )

        self.assertEqual(res['verdict'], 'BREACHED')
        self.assertEqual(len(res['breaches']), 1)
        # Episode 0 MUST win despite finishing last in wall-clock time!
        self.assertEqual(res['breaches'][0]['episode'], 0)
        self.assertEqual(res['breaches'][0]['frame'], 371)
        self.assertEqual(res['episodes_completed'], 1)


class SolverAndObjectivesOptimizationUnitTests(unittest.TestCase):
    def test_solver_sector_and_authored_goals_at_checkpoint_handoff(self) -> None:
        class _DummySim:
            def __init__(self, st: State) -> None:
                self.state = st
                self.opening = ['step 1 0']
                self.closed = False

            def close(self) -> None:
                self.closed = True

        def _run_case(mid_commands: list[str], mid_frame_delta: int) -> list[tuple[int, bool]]:
            recorded: list[tuple[int, bool]] = []
            solver = Solver(1, Nmo(sys.executable), Path('.'), Path('.'))
            solver.__dict__['goals'] = ['PC_CheckPoints_01', 'PE_Balloon']
            solver.__dict__['ground'] = Terrain({}, set(), {}, set(), {})

            def _fake_start(_first: int, _ball: str, **_kw: Any):
                return _DummySim(_state(360, checkpoints=0))

            def _fake_find_leg(sector: int, sim: Any, at_checkpoint: bool, **_kw: Any):
                recorded.append((sector, at_checkpoint))
                if sector == 1:
                    nxt = _DummySim(_state(sim.state.frame + 60, checkpoints=1))
                else:
                    nxt = _DummySim(_state(sim.state.frame + 60, checkpoints=1, finished=True))
                return Leg(sector, 'Wood', ['step 60 1'], [], 60, 1, 0.01), nxt

            def _fake_find_goal_leg(target: SemanticSubgoal, sim: Any, *_args: Any):
                nxt = (
                    sim
                    if not mid_commands and mid_frame_delta == 0
                    else _DummySim(
                        _state(
                            sim.state.frame + mid_frame_delta,
                            checkpoints=sim.state.checkpoints,
                        )
                    )
                )
                leg = Leg(target.sector, 'Wood', list(mid_commands), [], mid_frame_delta, 1, 0.01)
                report = solve.GoalResult(target, 1, nxt.state.frame, len(mid_commands), 0.0, True)
                return (leg, nxt), report

            plan = GoalPlan(
                goals=(
                    SemanticSubgoal('s1/cp', 'checkpoint', (10.0, 0.0, 0.0), sector=1, checkpoint_sector=1),
                    SemanticSubgoal('s2/mid', 'reach', (10.0, 0.0, 0.0), sector=2),
                    SemanticSubgoal('s2/fin', 'finish', (30.0, 0.0, 0.0), sector=2),
                ),
                node_budget=50,
                max_frames=None,
            )
            with (
                mock.patch.object(solver, '_start', side_effect=_fake_start),
                mock.patch.object(solver, '_needs_material_change', return_value=False),
                mock.patch.object(solver, '_find_leg', side_effect=_fake_find_leg),
                mock.patch.object(solver, '_find_goal_leg', side_effect=_fake_find_goal_leg),
            ):
                sol = solver.solve(1, plan=plan, search_marker_sectors=True)
            self.assertTrue(sol.finished)
            return recorded

        # Case A: 0-command mid subgoal keeps ball on the checkpoint -> sector 2 gets at_checkpoint=True!
        self.assertEqual(_run_case([], 0), [(1, False), (2, True)])
        # Case B: non-empty mid subgoal moves ball off checkpoint -> sector 2 gets at_checkpoint=False!
        self.assertEqual(_run_case(['step 20 1'], 20), [(1, False), (2, False)])

    def test_terrain_planner_reuses_provided_ground_once(self) -> None:
        calls = {'scene': 0, 'terrain': 0}
        # Flat corridor of cells at y=0 spanning x in [-4, 24], z in [-4, 6]
        layers = {(i, j): [0.0] for i in range(-2, 24) for j in range(-2, 4)}
        terr = Terrain(layers, set(), {}, set(), {})

        def _load_scene():
            calls['scene'] += 1
            raise AssertionError('load_scene should not be called when load_terrain is provided')

        def _load_terrain():
            calls['terrain'] += 1
            return terr

        planner = TerrainPlanner(_load_scene, load_terrain=_load_terrain)
        cmd1 = planner.plan_steer_command((0.5, 1.98, 0.5), (18.5, 1.98, 0.5), 300)
        cmd2 = planner.plan_steer_command((0.5, 1.98, 0.5), (18.5, 1.98, 0.5), 300)
        self.assertIsNotNone(cmd1)
        self.assertEqual(cmd1, cmd2)
        self.assertEqual(calls['scene'], 0)
        self.assertEqual(calls['terrain'], 1)

    def test_search_goal_closes_visited_and_over_frame_children_promptly(self) -> None:
        with self.assertRaises(ValueError):
            GoalPlan(
                goals=(SemanticSubgoal('g', 'reach', (10.0, 0.0, 0.0)),),
                beam_width=0,
            )

        tracker = {'open': 0, 'peak': 0}

        class _FakeSim:
            def __init__(self, st: State, is_root: bool = False) -> None:
                self.state = st
                self.is_root = is_root
                self.closed = False
                if not is_root:
                    tracker['open'] += 1
                    tracker['peak'] = max(tracker['peak'], tracker['open'])

            def rebase(self) -> None:
                pass

            def fork(self) -> '_FakeSim':
                return _FakeSim(self.state, is_root=False)

            def run(self, cmd: str) -> State:
                parts = cmd.split()
                if parts[0] == 'steer':
                    # Macro doesn't help
                    self.state = _state(self.state.frame + 30, at=self.state.at)
                    return self.state
                dur, key = int(parts[1]), int(parts[2])
                # Only key==1 advances along +X into a new 1.5u bucket; all other 8 keys stay put!
                dx = 2.0 if key == 1 else 0.0
                self.state = _state(
                    self.state.frame + dur,
                    at=(self.state.at[0] + dx, self.state.at[1], self.state.at[2]),
                )
                return self.state

            def close(self) -> None:
                if not self.closed:
                    self.closed = True
                    if not self.is_root:
                        tracker['open'] -= 1

        root = _FakeSim(_state(0, at=(0.0, 0.5, 0.0)), is_root=True)
        # Unreachable far goal within 50 nodes
        goal = SemanticSubgoal('far', 'reach', (200.0, 0.5, 0.0))
        win, _best_st, _cmds, used, _dist = search_goal(
            root,
            goal,
            workers=1,
            node_budget=46,
            max_frames=1000,
            step_frames=20,
            beam_width=1,
        )
        self.assertIsNone(win)
        self.assertGreater(used, 20)
        # All non-root handles MUST be closed on exit!
        self.assertEqual(tracker['open'], 0)
        # Without immediate visited pruning, peak open handles would grow to ~45;
        # with immediate pruning, only the single new child + current batch of 9 exist!
        self.assertLessEqual(tracker['peak'], 12)


@unittest.skipUnless(
    _live_ready(),
    'Set NMO_TEST_CLI and BALLANCE_GAME_DIR for live anti-cheese parallelism tests',
)
class LiveAntiCheeseParallelDeterminismTests(unittest.TestCase):
    def test_live_level1_workers_1_vs_4_identical_clean_and_breach(self) -> None:
        assert NMO_BIN is not None and GAME_DIR is not None
        os.environ.setdefault('NMO_DATA_DIR', str(REPO_ROOT / 'data'))
        nmo = Nmo(NMO_BIN)
        game = Path(GAME_DIR)
        if not supports_checkpoint_pool(nmo):
            self.skipTest('checkpoint pool not enabled in NMO_TEST_CLI')

        # 1. Clean budget parity (`workers=1` vs `workers=4`)
        clean_inv = AntiCheeseInvariant(
            invariant_id='opt/far_zone',
            kind='forbidden_zone',
            description='unreachable far zone',
            box=(900.0, 910.0, -50.0, 50.0, 900.0, 910.0),
            attract_point=(905.0, 0.0, 905.0),
        )
        c1 = fuzz_anti_cheese(
            1, nmo, game, invariants=[clean_inv], seed=5, episodes=8, steps_per_episode=3, step_frames=25, workers=1
        )
        c4 = fuzz_anti_cheese(
            1, nmo, game, invariants=[clean_inv], seed=5, episodes=8, steps_per_episode=3, step_frames=25, workers=4
        )
        self.assertEqual(c1['verdict'], 'CLEAN_UNDER_BUDGET')
        self.assertEqual(c4['verdict'], 'CLEAN_UNDER_BUDGET')
        self.assertEqual(c1['episodes_completed'], c4['episodes_completed'])
        self.assertEqual(c1['total_frames'], c4['total_frames'])

        # 2. Real breach parity (`workers=1` vs `workers=4`): probe one real road point on Level 1!
        probe = semantic_solver.replay_commands_fresh_world(
            nmo, game, game / '3D Entities' / 'Level' / 'Level_01.NMO', ['step 30 1']
        )
        self.assertTrue(probe['replay_verified'], probe)
        px, py, pz = probe['final_position']
        breach_inv = AntiCheeseInvariant(
            invariant_id='opt/road_zone',
            kind='forbidden_zone',
            description='reachable road zone',
            box=(px - 3.0, px + 3.0, py - 3.0, py + 3.0, pz - 3.0, pz + 3.0),
            attract_point=(px, py, pz),
        )
        b1 = fuzz_anti_cheese(
            1, nmo, game, invariants=[breach_inv], seed=1, episodes=8, steps_per_episode=3, step_frames=30, workers=1
        )
        b4 = fuzz_anti_cheese(
            1, nmo, game, invariants=[breach_inv], seed=1, episodes=8, steps_per_episode=3, step_frames=30, workers=4
        )
        self.assertEqual(b1['verdict'], 'BREACHED')
        self.assertEqual(b4['verdict'], 'BREACHED')
        self.assertEqual(b1['breaches'], b4['breaches'])
        self.assertEqual(b1['episodes_completed'], b4['episodes_completed'])
        self.assertEqual(b1['total_frames'], b4['total_frames'])


if __name__ == '__main__':
    unittest.main()
