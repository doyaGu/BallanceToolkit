"""Patch 0 verifier correctness tests and GPT adversarial counterexample fixtures.

Covers:
- P0-1: phantom checkpoint proximity rejection, empty ball rejection on `required_ball`,
  exact box name binding (no prefix collision), disconnected room BFS error, sector
  interleaving of rooms and checkpoints, zero-command initial subgoal parity, `sector_completed`
  vs `level_finished`.
- P0-3: transient mid-episode forbidden-zone breach caught by step-by-step `advance`
  (Level 1 frame-390 hit -> frame-420 exit counterexample).
- P0-4: oriented `forbidden_section` (rejects same-side grazing & respects `y_min`/`y_max`),
  directed `blocked_push` edge `(from_tile -> to_tile)` (rejects legal side/opposite entry),
  strict `setup_commands` isolation from episode breach attribution, worker error -> `ERROR`,
  unconfirmed candidate / replay mismatch -> `INCONCLUSIVE` (never `CLEAN_UNDER_BUDGET`).
- P1-1: `cli._merge_pipeline_status` and `_run_pipeline` severity preservation (`failed` is
  never downgraded to `review` by a later `inconclusive` stage).
"""

from __future__ import annotations

from contextlib import contextmanager, redirect_stdout
import io
import json
import os
from pathlib import Path
import sys
import tempfile
from typing import Any
import unittest
from unittest import mock

REPO_ROOT = Path(__file__).resolve().parents[3]
APP_ROOT = Path(__file__).resolve().parents[1]
if str(APP_ROOT) not in sys.path:
    sys.path.insert(0, str(APP_ROOT))

from ballance import cli  # noqa: E402
from ballance.autoplay.sim import State  # noqa: E402
from ballance.core.nmo import Nmo  # noqa: E402
from ballance.verify import anti_cheese  # noqa: E402
from ballance.verify.anti_cheese import (  # noqa: E402
    AntiCheeseInvariant,
    derive_anti_cheese_invariants,
    evaluate_invariant_breach,
    fuzz_anti_cheese,
)
from ballance.verify.semantic_solver import (  # noqa: E402
    SemanticSubgoal,
    _bfs_room_tiles,
    _subgoal_satisfied,
    _subgoal_state_bucket,
    derive_semantic_subgoals,
    replay_commands_fresh_world,
    solve_level_hierarchical,
    supports_checkpoint_pool,
)

NMO_BIN = os.environ.get('NMO_TEST_CLI')
GAME_DIR = os.environ.get('BALLANCE_GAME_DIR')


def _live_level1_path() -> Path | None:
    if not NMO_BIN or not GAME_DIR:
        return None
    if not Path(NMO_BIN).is_file():
        return None
    lvl1 = Path(GAME_DIR) / '3D Entities' / 'Level' / 'Level_01.NMO'
    if not lvl1.is_file():
        return None
    if not (Path(GAME_DIR) / '3D Entities' / 'Gameplay.nmo').is_file():
        return None
    return lvl1


def _state(
    frame: int = 360,
    *,
    deaths: int = 0,
    checkpoints: int = 0,
    finished: bool = False,
    ball: str = 'Wood',
    at: tuple[float, float, float] = (0.0, 0.5, 0.0),
    bodies: dict[int, tuple[str, tuple[float, float, float]]] | None = None,
) -> State:
    return State(
        frame=frame,
        deaths=deaths,
        checkpoints=checkpoints,
        finished=finished,
        ball=ball,
        at=at,
        velocity=(0.0, 0.0, 0.0),
        bodies=bodies,
        next=None,
        grounded=None,
        camera=None,
    )


class Patch0OfflineUnitTests(unittest.TestCase):
    def test_p0_1_phantom_checkpoint_proximity_rejected(self) -> None:
        sg = SemanticSubgoal('fixture/phantom', 'checkpoint', (10.0, 0.5, 0.0), radius=5.0)
        # Ball stands directly on the target coordinate, but checkpoints did NOT increment!
        st = _state(390, checkpoints=0, at=(10.0, 0.5, 0.0))
        self.assertFalse(_subgoal_satisfied(sg, st, base_checkpoints=0))
        # Real checkpoint event increments counter -> accepted.
        st_real = _state(395, checkpoints=1, at=(10.0, 0.5, 0.0))
        self.assertTrue(_subgoal_satisfied(sg, st_real, base_checkpoints=0))

    def test_p0_1_required_ball_rejects_empty_ball_name(self) -> None:
        sg = SemanticSubgoal('reach/stone', 'reach', (5.0, 0.5, 0.0), radius=2.5, required_ball='Stone')
        st_empty = _state(400, ball='', at=(5.0, 0.5, 0.0))
        st_wrong = _state(400, ball='Wood', at=(5.0, 0.5, 0.0))
        st_right = _state(400, ball='Stone', at=(5.0, 0.5, 0.0))
        self.assertFalse(_subgoal_satisfied(sg, st_empty, base_checkpoints=0))
        self.assertFalse(_subgoal_satisfied(sg, st_wrong, base_checkpoints=0))
        self.assertTrue(_subgoal_satisfied(sg, st_right, base_checkpoints=0))

    def test_p0_1_push_box_exact_body_name_binding_and_bucket(self) -> None:
        sg = SemanticSubgoal(
            'room/push/1',
            'push_box',
            (15.0, 0.5, 0.0),
            radius=2.4,
            box_name='P_Box_1',
        )
        # Prefix-colliding body `P_Box_10` sits at the target while `P_Box_1` is still far away.
        st_wrong_box = _state(
            420,
            at=(12.0, 0.5, 0.0),
            bodies={
                10: ('P_Box_10', (15.0, 0.5, 0.0)),
                1: ('P_Box_1', (0.0, 0.5, 0.0)),
            },
        )
        self.assertFalse(_subgoal_satisfied(sg, st_wrong_box, base_checkpoints=0))
        st_right_box = _state(
            450,
            at=(12.0, 0.5, 0.0),
            bodies={
                10: ('P_Box_10', (0.0, 0.5, 0.0)),
                1: ('P_Box_1', (15.0, 0.5, 0.0)),
            },
        )
        self.assertTrue(_subgoal_satisfied(sg, st_right_box, base_checkpoints=0))
        # Bucket differentiates box position even when ball pose is identical (pool + fork parity).
        self.assertNotEqual(
            _subgoal_state_bucket(sg, st_wrong_box),
            _subgoal_state_bucket(sg, st_right_box),
        )

    def test_p0_1_disconnected_room_raises_and_sector_interleaving(self) -> None:
        disconnected_room = {
            'entity_id': 'broken_room',
            'player_edges': [{'from_tile': 't0', 'to_tile': 't1'}],
        }
        with self.assertRaises(ValueError):
            _bfs_room_tiles(disconnected_room, 't0', 't_island')

        # Two rooms across sectors 1 and 2 + checkpoint exiting sector 1 -> must interleave!
        sem = {
            'rooms': [
                {
                    'entity_id': 'room_s1',
                    'sector': 1,
                    'entry_tile': 'a0',
                    'exit_tile': 'a1',
                    'tiles': [
                        {'local_id': 'a0', 'center': [0.0, 0.0, 0.0]},
                        {'local_id': 'a1', 'center': [7.5, 0.0, 0.0]},
                    ],
                    'player_edges': [{'from_tile': 'a0', 'to_tile': 'a1'}],
                },
                {
                    'entity_id': 'room_s2',
                    'sector': 2,
                    'entry_tile': 'b0',
                    'exit_tile': 'b1',
                    'tiles': [
                        {'local_id': 'b0', 'center': [30.0, 0.0, 0.0]},
                        {'local_id': 'b1', 'center': [37.5, 0.0, 0.0]},
                    ],
                    'player_edges': [{'from_tile': 'b0', 'to_tile': 'b1'}],
                },
            ],
            'checkpoints': [
                {'entity_id': 'cp_1', 'native_name': 'PE_Levelende_1', 'sector_before': 1, 'position': [18.0, 0.0, 0.0]}
            ],
        }
        sgs = derive_semantic_subgoals(sem, include_finish=False)
        ids = [sg.subgoal_id for sg in sgs]
        self.assertEqual(
            ids,
            ['room_s1/tile/1', 'room_s1/tile/2', 'cp_1', 'room_s2/tile/1', 'room_s2/tile/2'],
        )

    def test_p0_4_forbidden_section_rejects_same_side_graze_and_respects_y_bounds(self) -> None:
        witness = {
            'probes': [
                {
                    'probe_id': 'decoy_bridge',
                    'role': 'decoy_shortcut',
                    'forbidden_sections': [
                        {
                            'section_id': 'sec_cut',
                            'center': [20.0, 0.0, 0.0],
                            'normal': [1.0, 0.0, 0.0],
                            'half_width': 3.5,
                            'y_min': -1.0,
                            'y_max': 4.0,
                        }
                    ],
                }
            ]
        }
        invs = derive_anti_cheese_invariants(None, witness)
        self.assertEqual(len(invs), 1)
        inv = invs[0]
        self.assertEqual(inv.kind, 'forbidden_section')
        self.assertIsNotNone(inv.section)

        # 1. Grazing parallel along the negative side (`x=18.5 -> 19.2`, never crossing `x=20`) -> NO breach!
        prev_graze = _state(360, at=(18.5, 0.5, -2.0))
        cur_graze = _state(390, at=(19.2, 0.5, +2.0))
        self.assertIsNone(evaluate_invariant_breach(inv, cur_graze, prev_state=prev_graze))

        # 2. Crossing above `y_max=4.0` (e.g. an upper overpass at `y=12.0`) -> NO breach!
        prev_high = _state(360, at=(18.0, 12.0, 0.0))
        cur_high = _state(390, at=(22.0, 12.0, 0.0))
        self.assertIsNone(evaluate_invariant_breach(inv, cur_high, prev_state=prev_high))

        # 3. Actual plane crossing inside lateral width & Y range -> BREACH!
        prev_cross = _state(360, at=(18.0, 0.5, 1.0))
        cur_cross = _state(390, at=(22.0, 0.5, 1.0))
        hit = evaluate_invariant_breach(inv, cur_cross, prev_state=prev_cross)
        self.assertIsNotNone(hit)
        assert hit is not None
        self.assertEqual(hit['section_id'], 'sec_cut')
        self.assertEqual(hit['direction'], 1)

    def test_p0_4_blocked_push_rejects_legal_side_and_opposite_entry_and_prefix_box(self) -> None:
        # Forbidden push is strictly `(0,0,0) -> (7.5,0,0)` for `P_Box_1`.
        inv = AntiCheeseInvariant(
            invariant_id='room1/blocked_push/1/P_Box_1',
            kind='blocked_push',
            body_name='P_Box_1',
            from_target=(0.0, 0.5, 0.0),
            target=(7.5, 0.5, 0.0),
            radius=2.5,
        )
        # 1. Legal side entry from `(7.5, 0.5, 7.5)` -> `(7.5, 0.5, 0.0)` -> NO breach!
        self.assertIsNone(
            evaluate_invariant_breach(
                inv,
                _state(420, bodies={1: ('P_Box_1', (7.5, 0.5, 0.0))}),
                prev_state=_state(390, bodies={1: ('P_Box_1', (7.5, 0.5, 7.5))}),
            )
        )
        # 2. Legal side settle already on `to_tile` side `(5.0, 0.5, 2.2)` -> `(7.0, 0.5, 0.5)` -> NO breach!
        self.assertIsNone(
            evaluate_invariant_breach(
                inv,
                _state(420, bodies={1: ('P_Box_1', (7.0, 0.5, 0.5))}),
                prev_state=_state(390, bodies={1: ('P_Box_1', (5.0, 0.5, 2.2))}),
            )
        )
        # 3. Legal opposite entry from `(15.0, 0.5, 0.0)` -> `(7.5, 0.5, 0.0)` -> NO breach!
        self.assertIsNone(
            evaluate_invariant_breach(
                inv,
                _state(420, bodies={1: ('P_Box_1', (7.5, 0.5, 0.0))}),
                prev_state=_state(390, bodies={1: ('P_Box_1', (15.0, 0.5, 0.0))}),
            )
        )
        # 4. Prefix-colliding box `P_Box_10` pushed across the forbidden edge -> NO breach for `P_Box_1`!
        self.assertIsNone(
            evaluate_invariant_breach(
                inv,
                _state(420, bodies={10: ('P_Box_10', (7.5, 0.5, 0.0))}),
                prev_state=_state(390, bodies={10: ('P_Box_10', (0.0, 0.5, 0.0))}),
            )
        )
        # 5. Box pressed against stopper on `from_tile` side without crossing (`x=3.2 < 3.75`) -> NO breach!
        self.assertIsNone(
            evaluate_invariant_breach(
                inv,
                _state(420, bodies={1: ('P_Box_1', (3.2, 0.5, 0.0))}),
                prev_state=_state(390, bodies={1: ('P_Box_1', (0.0, 0.5, 0.0))}),
            )
        )
        # Both positions are already on the destination side of the seam at x=3.75.
        self.assertIsNone(
            evaluate_invariant_breach(
                inv,
                _state(391, bodies={1: ('P_Box_1', (4.05, 0.5, 0.0))}),
                prev_state=_state(390, bodies={1: ('P_Box_1', (3.85, 0.5, 0.0))}),
            )
        )
        # 6. Genuine forbidden push `(0.0, 0.5, 0.0)` -> `(7.5, 0.5, 0.0)` -> BREACH!
        hit = evaluate_invariant_breach(
            inv,
            _state(420, bodies={1: ('P_Box_1', (7.5, 0.5, 0.0))}),
            prev_state=_state(390, bodies={1: ('P_Box_1', (0.0, 0.5, 0.0))}),
        )
        self.assertIsNotNone(hit)
        assert hit is not None
        self.assertEqual(hit['body'], 'P_Box_1')

    def test_p0_4_fuzz_worker_error_and_replay_mismatch_never_report_clean(self) -> None:
        inv = AntiCheeseInvariant('fz', 'forbidden_zone', box=(10.0, 20.0, -2.0, 4.0, -5.0, 5.0))
        root_state = _state(360, at=(0.0, 0.5, 0.0))

        class _FakeClient:
            def __init__(self, *, fail_worker: bool = False, hit_pos: bool = False) -> None:
                self.peak_rss = 1024
                self._next_node = 10
                self._fail_worker = fail_worker
                self._hit_pos = hit_pos
                self._pending_jobs: list[int] = []

            def request(self, op: str, **kwargs: Any) -> dict[str, Any]:
                if op == 'submit_batch':
                    items = kwargs['items']
                    jobs = [{'job': i + 1} for i in range(len(items))]
                    self._pending_jobs = [j['job'] for j in jobs]
                    return {'jobs': jobs}
                if op == 'wait_any':
                    results = []
                    for jid in kwargs['jobs']:
                        if self._fail_worker and jid == 1:
                            results.append({'job': jid, 'ok': False, 'error': 'simulated worker crash'})
                        else:
                            self._next_node += 1
                            px = 15.0 if self._hit_pos else 1.0
                            results.append(
                                {
                                    'job': jid,
                                    'ok': True,
                                    'node': self._next_node,
                                    'state': {
                                        'frame': 395,
                                        'gameplay': {'deaths': 0, 'checkpoints': 0, 'finished': False},
                                        'ball': {'name': 'Ball_Wood', 'position': [px, 0.5, 0.0], 'velocity': [0.0, 0.0, 0.0]},
                                    },
                                }
                            )
                    return {'results': results}
                if op == 'advance':
                    self._next_node += 1
                    px = 15.0 if self._hit_pos else 1.0
                    return {
                        'node': self._next_node,
                        'state': {
                            'frame': 395,
                            'gameplay': {'deaths': 0, 'checkpoints': 0, 'finished': False},
                            'ball': {'name': 'Ball_Wood', 'position': [px, 0.5, 0.0], 'velocity': [0.0, 0.0, 0.0]},
                        },
                    }
                if op in ('release', 'release_batch'):
                    return {'ok': True}
                raise AssertionError(f'unexpected op {op}')

        with tempfile.TemporaryDirectory(prefix='p0-fuzz-mock-') as td:
            fake_lvl = Path(td) / 'fake.nmo'
            fake_lvl.write_bytes(b'NMO')
            nmo = Nmo(sys.executable)

            # Case A: worker returns `ok: False` -> MUST report `ERROR` (`status='failed'`), never `CLEAN_UNDER_BUDGET`!
            @contextmanager
            def _open_err(*_a: Any, **_k: Any):
                yield _FakeClient(fail_worker=True), 1, root_state, []

            with (
                mock.patch('ballance.runtime.control.supports_checkpoint_pool', return_value=True),
                mock.patch.object(anti_cheese, 'open_level_pool', side_effect=_open_err),
                mock.patch.object(
                    anti_cheese,
                    '_scan_episode',
                    return_value=(_state(395, at=(1.0, 0.5, 0.0)), None),
                ),
            ):
                res_err = fuzz_anti_cheese(
                    fake_lvl,
                    nmo,
                    Path(td),
                    invariants=[inv],
                    seed=1,
                    episodes=2,
                    steps_per_episode=2,
                    workers=2,
                )
            self.assertEqual(res_err['status'], 'failed')
            self.assertEqual(res_err['verdict'], 'ERROR')
            self.assertGreaterEqual(len(res_err['worker_errors']), 1)

            # Case B: pool finds a candidate hit, but fresh replay fails to confirm it ->
            # MUST NOT stop early as CLEAN; MUST return `INCONCLUSIVE` with `replay_mismatches > 0`!
            @contextmanager
            def _open_mismatch(*_a: Any, **_k: Any):
                yield _FakeClient(hit_pos=True), 1, root_state, []

            with (
                mock.patch('ballance.runtime.control.supports_checkpoint_pool', return_value=True),
                mock.patch.object(anti_cheese, 'open_level_pool', side_effect=_open_mismatch),
                mock.patch.object(
                    anti_cheese,
                    '_scan_episode',
                    return_value=(
                        _state(395, at=(15.0, 0.5, 0.0)),
                        {'invariant_id': 'fz', 'command_index': 0},
                    ),
                ),
                mock.patch.object(anti_cheese, '_confirm_breach_fresh_world', return_value=None),
            ):
                res_inc = fuzz_anti_cheese(
                    fake_lvl,
                    nmo,
                    Path(td),
                    invariants=[inv],
                    seed=1,
                    episodes=2,
                    steps_per_episode=2,
                    workers=2,
                    stop_on_first_breach=True,
                )
            self.assertEqual(res_inc['status'], 'inconclusive')
            self.assertIn('INCONCLUSIVE', res_inc['verdict'])
            self.assertGreaterEqual(res_inc['replay_mismatches'], 1)
            self.assertEqual(res_inc['episodes_run'], 2)

    def test_p1_1_pipeline_failed_status_never_downgraded_by_inconclusive(self) -> None:
        self.assertEqual(cli._merge_pipeline_status('passed', 'review'), 'review')
        self.assertEqual(cli._merge_pipeline_status('passed', 'inconclusive'), 'review')
        self.assertEqual(cli._merge_pipeline_status('review', 'failed'), 'failed')
        self.assertEqual(cli._merge_pipeline_status('failed', 'inconclusive'), 'failed')
        self.assertEqual(cli._merge_pipeline_status('failed', 'review'), 'failed')
        self.assertEqual(cli._merge_pipeline_status('failed', 'passed'), 'failed')

        # End-to-end `_run_pipeline` check: camera fails, subsequent solve is inconclusive ->
        # overall pipeline status MUST remain `failed` (exit code 1), NOT `review`!
        with tempfile.TemporaryDirectory(prefix='p1-pipe-') as td:
            root = Path(td)
            route_path = root / 'route.json'
            route_path.write_text(
                json.dumps(
                    {
                        'schema_version': 1,
                        'name': 'P1PipeTest',
                        'start': {'x': 0.0, 'z': 0.0, 'heading': '+x'},
                        'sectors': [[{'road': 10}]],
                    }
                ),
                encoding='utf-8',
            )
            pipe = root / 'pipeline.json'
            pipe.write_text(
                json.dumps(
                    {
                        'out': 'out',
                        'route': 'route.json',
                        'camera': {'step': 5.0},
                        'solve': {'node_budget': 10},
                    }
                ),
                encoding='utf-8',
            )
            fake_cam = {
                'status': 'failed',
                'samples_tested': 10,
                'occluded_samples': 3,
                'blind_spots': 2,
                'forced_switches': 1,
                'head_on_only_samples': 0,
                'lookahead_blocked_samples': 0,
                'suggestions': [],
            }
            fake_solve = {
                'status': 'inconclusive',
                'verdict': 'INCONCLUSIVE (budget exhausted)',
                'nodes_expanded': 10,
                'solve_seconds': 0.1,
                'replay': None,
            }
            buf = io.StringIO()
            with (
                mock.patch.object(cli, 'load_scene', return_value=[]),
                mock.patch.object(cli, 'analyze_camera_occlusion', return_value=fake_cam),
                mock.patch.object(cli, 'solve_level_hierarchical', return_value=fake_solve),
                mock.patch.object(cli, '_resolve_nmo', return_value=Nmo(sys.executable)),
                mock.patch.object(cli, '_resolve_game', return_value=root),
                redirect_stdout(buf),
            ):
                rc = cli.main(['pipeline', str(pipe), '--json'])
            out = json.loads(buf.getvalue())
            self.assertEqual(rc, 1)
            self.assertEqual(out['status'], 'failed')
            self.assertEqual(out['stages']['camera']['status'], 'failed')
            self.assertEqual(out['stages']['solve']['status'], 'inconclusive')


@unittest.skipUnless(
    _live_level1_path() is not None,
    'Set NMO_TEST_CLI and BALLANCE_GAME_DIR (with Level_01.NMO) for live Patch 0 counterexamples',
)
class Patch0LiveLevel1CounterexampleTests(unittest.TestCase):
    def test_live_level1_phantom_checkpoint_and_transient_zone_and_setup_isolation(self) -> None:
        lvl1 = _live_level1_path()
        assert lvl1 is not None and NMO_BIN is not None and GAME_DIR is not None
        os.environ.setdefault('NMO_DATA_DIR', str(REPO_ROOT / 'data'))
        nmo = Nmo(NMO_BIN)
        game = Path(GAME_DIR)
        has_pool = supports_checkpoint_pool(nmo)

        # Probe real Level 1 positions at opening (frame 360), after 1st `step 30 1` (~frame 390),
        # and after 2nd `step 30 1` (~frame 420) using an independent fresh-world run.
        r0 = replay_commands_fresh_world(nmo, game, lvl1, [])
        r1 = replay_commands_fresh_world(nmo, game, lvl1, ['step 30 1'])
        r2 = replay_commands_fresh_world(nmo, game, lvl1, ['step 30 1', 'step 30 1'])
        self.assertTrue(r0['replay_verified'], r0)
        self.assertTrue(r1['replay_verified'], r1)
        self.assertTrue(r2['replay_verified'], r2)
        p0 = tuple(float(v) for v in r0['final_position'])
        p1 = tuple(float(v) for v in r1['final_position'])
        p2 = tuple(float(v) for v in r2['final_position'])
        self.assertEqual(r1['checkpoints'], 0)
        # Ensure frame 390 and frame 420 are genuinely separated so a small zone around p1 is transient!
        sep = ((p2[0] - p1[0]) ** 2 + (p2[2] - p1[2]) ** 2) ** 0.5
        self.assertGreater(sep, 1.0, f'Expected distinct positions between frame 390 ({p1}) and 420 ({p2})')

        # 1. GPT P0-1 counterexample: declare frame-390 ordinary road position as a `checkpoint`.
        #    Fresh replay of `step 30 1` MUST REJECT it (`checkpoints == 0`), never return `replay_verified=True`!
        phantom_cp = SemanticSubgoal('fixture/phantom', 'checkpoint', p1, radius=5.0)
        rep_phantom = replay_commands_fresh_world(
            nmo,
            game,
            lvl1,
            ['step 30 1'],
            subgoals=[phantom_cp],
            require_finish=False,
        )
        self.assertFalse(rep_phantom['replay_verified'], rep_phantom)
        self.assertEqual(rep_phantom['checkpoints'], 0)
        self.assertEqual(rep_phantom['completed_subgoals'], [])
        self.assertFalse(rep_phantom['sector_completed'])
        self.assertFalse(rep_phantom['level_finished'])

        # 2. P0-1 zero-command already-satisfied subgoal at opening position:
        #    Search AND fresh replay MUST agree and both verify with `commands == []`!
        already_at_start = SemanticSubgoal('fixture/start', 'reach', p0, radius=1.5)
        res_zero = solve_level_hierarchical(
            lvl1,
            nmo,
            game,
            workers=1,
            node_budget=10,
            max_frames=600,
            subgoals=[already_at_start],
            require_finish=False,
        )
        self.assertEqual(res_zero['status'], 'passed', res_zero)
        self.assertEqual(res_zero['commands'], [])
        self.assertFalse(res_zero['sector_completed'])
        self.assertTrue(res_zero['subgoals_completed'])
        self.assertFalse(res_zero['level_finished'])
        self.assertTrue(res_zero['replay']['replay_verified'])
        self.assertEqual(res_zero['replay']['completed_subgoals'], ['fixture/start'])

        for horizon, verdict in [(359, 'INCONCLUSIVE (budget exhausted)'), (360, 'PASS')]:
            with self.subTest(horizon=horizon):
                result = solve_level_hierarchical(
                    lvl1,
                    nmo,
                    game,
                    subgoals=[already_at_start],
                    require_finish=False,
                    max_frames=horizon,
                    node_budget=0,
                )
                self.assertEqual(result['verdict'], verdict)
        # 3. GPT P0-3 counterexample: tiny forbidden zone around frame-390 position `p1`,
        #    which the ball enters on 1st `step 30 1` and has ALREADY EXITED by 2nd `step 30 1` (`p2`).
        #    Step-by-step `fuzz_anti_cheese` MUST catch and confirm this transient breach!
        r_zone = min(0.6, sep * 0.4)
        transient_inv = AntiCheeseInvariant(
            invariant_id='fixture/transient_f390',
            kind='forbidden_zone',
            description='Small zone around frame-390 road position exited by frame 420',
            box=(
                p1[0] - r_zone,
                p1[0] + r_zone,
                p1[1] - 2.0,
                p1[1] + 2.0,
                p1[2] - r_zone,
                p1[2] + r_zone,
            ),
        )
        # Confirm p2 is strictly outside the zone (whole-episode probe would miss it!).
        self.assertIsNone(evaluate_invariant_breach(transient_inv, _state(r2['final_frame'], at=p2)))

        with mock.patch.object(
            anti_cheese,
            '_generate_adversarial_episode',
            return_value=['step 30 1', 'step 30 1'],
        ):
            fuzz_transient = fuzz_anti_cheese(
                lvl1,
                nmo,
                game,
                invariants=[transient_inv],
                seed=1,
                episodes=2,
                steps_per_episode=2,
                step_frames=30,
                workers=2 if has_pool else 1,
            )
        self.assertEqual(fuzz_transient['status'], 'failed', fuzz_transient)
        self.assertEqual(fuzz_transient['verdict'], 'BREACHED')
        self.assertEqual(len(fuzz_transient['breaches']), 1)
        self.assertTrue(fuzz_transient['breaches'][0]['replay_verified'])
        self.assertEqual(fuzz_transient['breaches'][0]['command_index'], 0)
        self.assertEqual(fuzz_transient['breaches'][0]['episode_commands'], ['step 30 1'])

        # 4. P0-2 / P0-4 setup isolation: when `setup_commands=['step 30 1']` crosses the zone
        #    and the episode runs a second `step 30 1` (leaving to `p2`), fresh-world confirmation
        #    MUST NOT attribute the setup-phase hit to the episode!
        setup_hit = anti_cheese._confirm_breach_fresh_world(
            nmo,
            game,
            lvl1,
            ['step 30 1'],
            transient_inv,
            sector=1,
            ball='Wood',
            setup_commands=['step 30 1'],
        )
        self.assertIsNone(setup_hit, f'Setup-phase hit leaked into episode confirmation: {setup_hit}')

    def test_one_steer_transient_and_chord_and_dead_setup(self) -> None:
        nmo, game = Nmo(NMO_BIN), Path(GAME_DIR)
        zone = AntiCheeseInvariant(
            'zone',
            'forbidden_zone',
            box=(57.9515, 58.1515, 16.3127, 16.5127, -152.894, -152.694),
            attract_point=(90.0, 16.0, -152.8),
        )
        chord = AntiCheeseInvariant(
            'chord',
            'forbidden_section',
            section={
                'section_id': 'chord',
                'center': [58.0515, 15.80577, -152.93139],
                'normal': [1, 0, 0],
                'half_width': 0.15,
                'y_min': 15.79077,
                'y_max': 15.82077,
            },
            attract_point=zone.attract_point,
        )
        for rule, expected in [(zone, 'BREACHED'), (chord, 'CLEAN_UNDER_BUDGET')]:
            result = fuzz_anti_cheese(
                1,
                nmo,
                game,
                invariants=[rule],
                seed=1,
                episodes=1,
                steps_per_episode=2,
                step_frames=30,
            )
            self.assertEqual(result['verdict'], expected, result)
            if rule is zone:
                self.assertEqual(result['breaches'][0]['frame'], 390)
                self.assertEqual(len(result['breaches'][0]['episode_commands']), 1)
        dead = fuzz_anti_cheese(
            1, nmo, game, invariants=[zone], episodes=2, setup_commands=['steer 600 0 40,-100']
        )
        self.assertEqual(dead['episodes_completed'], 0)
        self.assertIn('INCONCLUSIVE', dead['verdict'])

    def test_semantic_worker_width_preserves_candidate_order(self) -> None:
        nmo, game = Nmo(NMO_BIN), Path(GAME_DIR)
        if not supports_checkpoint_pool(nmo):
            self.skipTest('requires checkpoint workers')
        from ballance.autoplay import objectives

        expand = objectives.expand_batch
        runs = []
        for workers in (1, 4):
            rounds = []

            def record(items, width):
                rounds.append([(tuple(path), action) for _, action, path in items])
                return expand(items, width)

            with mock.patch.object(objectives, 'expand_batch', record):
                result = solve_level_hierarchical(
                    1,
                    nmo,
                    game,
                    subgoals=[SemanticSubgoal('reach', 'reach', (37.6, 16, -138.2), 3.2)],
                    max_frames=529,
                    node_budget=80,
                    step_frames=16,
                    workers=workers,
                    require_finish=False,
                    backend='pool',
                )
            self.assertEqual(result['verdict'], 'PASS', result)
            self.assertTrue(rounds)
            runs.append(
                (
                    rounds,
                    result['nodes_expanded'],
                    result['commands'],
                    result['replay']['final_frame'],
                )
            )
        self.assertEqual(runs[0], runs[1])


if __name__ == '__main__':
    unittest.main()
