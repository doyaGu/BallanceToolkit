"""Stage 2 tests: ResolvedRunInput wiring, safe backend='auto'/explicit 'pool',
SimPool/PoolSim thin orchestration, terrain & box-push macros, and single-command probe.
"""

from __future__ import annotations

import json
import os
from pathlib import Path
import sys
import tempfile
import unittest
from unittest import mock

REPO_ROOT = Path(__file__).resolve().parents[3]
APP_ROOT = Path(__file__).resolve().parents[1]
if str(APP_ROOT) not in sys.path:
    sys.path.insert(0, str(APP_ROOT))

from ballance.core import project
from ballance.core.nmo import Nmo  # noqa: E402
from ballance.route import build as route_build  # noqa: E402
from ballance.runtime import (  # noqa: E402
    State,
    clear_capability_cache,
    resolve_run_input,
    supports_checkpoint_pool,
)
from ballance.verify import semantic_solver  # noqa: E402
from ballance.verify.anti_cheese import AntiCheeseInvariant, fuzz_anti_cheese  # noqa: E402
from ballance.verify.semantic_solver import (  # noqa: E402
    SemanticSubgoal,
    _push_box_macro_commands,
    solve_level_hierarchical,
)

NMO_BIN = os.environ.get('NMO_TEST_CLI')
GAME_DIR = os.environ.get('BALLANCE_GAME_DIR')
ELEMENTS_DIR = os.environ.get('BALLANCE_ELEMENTS_DIR')


def _live_ready() -> bool:
    return bool(
        NMO_BIN
        and GAME_DIR
        and ELEMENTS_DIR
        and Path(NMO_BIN).is_file()
        and (Path(GAME_DIR) / '3D Entities' / 'Gameplay.nmo').is_file()
        and (Path(GAME_DIR) / '3D Entities' / 'Level' / 'Level_01.NMO').is_file()
        and (Path(ELEMENTS_DIR) / 'resource_index.json').is_file()
    )


class Stage2UnitTests(unittest.TestCase):
    def setUp(self) -> None:
        clear_capability_cache()

    def tearDown(self) -> None:
        clear_capability_cache()

    def test_explicit_backend_pool_never_silently_downgrades_in_solver_or_fuzzer(self) -> None:
        with tempfile.TemporaryDirectory(prefix='s2-backend-') as td:
            root = Path(td)
            lvl = root / 'Level_01.NMO'
            lvl.write_bytes(b'DUMMY_NMO')
            nmo = Nmo(sys.executable)
            sg = SemanticSubgoal('g1', 'reach', (5.0, 0.5, 0.0))
            inv = AntiCheeseInvariant('i1', 'forbidden_zone', box=(10.0, 20.0, -2.0, 2.0, -2.0, 2.0))

            with mock.patch('ballance.runtime.control.supports_checkpoint_pool', return_value=False):
                with self.assertRaises(RuntimeError):
                    solve_level_hierarchical(lvl, nmo, root, backend='pool', subgoals=[sg])
            with mock.patch(
                'ballance.runtime.control.supports_checkpoint_pool', return_value=False
            ):
                with self.assertRaises(RuntimeError):
                    fuzz_anti_cheese(lvl, nmo, root, backend='pool', invariants=[inv])

    def test_bare_nmo_rejects_unverified_sibling_semantics_in_solver(self) -> None:
        with tempfile.TemporaryDirectory(prefix='s2-bare-') as td:
            root = Path(td)
            lvl = root / 'Level_01.NMO'
            lvl.write_bytes(b'DUMMY_NMO')
            # Sibling gameplay_semantics.json present beside bare .nmo, but MUST NOT be auto-trusted!
            (root / 'gameplay_semantics.json').write_text(
                json.dumps({'checkpoints': [{'entity_id': 'cp1', 'position': [10.0, 0.0, 0.0]}]}),
                encoding='utf-8',
            )
            nmo = Nmo(sys.executable)
            with mock.patch('ballance.runtime.control.supports_checkpoint_pool', return_value=True):
                with self.assertRaisesRegex(ValueError, 'no semantic subgoals derived'):
                    solve_level_hierarchical(lvl, nmo, root, backend='pool')

    def test_future_sector_box_binds_only_after_the_checkpoint(self) -> None:
        from dataclasses import replace
        from ballance.autoplay.objectives import bind_goals

        start = State(
            360, 0, 0, False, 'Wood', (0, 0, 0), (0, 0, 0), {10: ('P_Box_MF', (4, 1, 0))}, None
        )
        goal = SemanticSubgoal(
            'later', 'push_box', (6, 1, 0), sector=2, box_name='P_Box_02', box_spawn=(4, 1, 0)
        )
        goals = [goal]
        bind_goals(goals, start, 1)
        self.assertIsNone(goals[0].body_id)
        bind_goals(goals, replace(start, checkpoints=1, bodies={20: ('P_Box_MF', (4, 1, 0))}), 2)
        self.assertEqual(goals[0].body_id, 20)

    def test_failed_sequential_batch_releases_all_children(self) -> None:
        parent = mock.Mock()
        first, second = mock.Mock(), mock.Mock()
        parent.fork.side_effect = [first, second]
        second.run.side_effect = RuntimeError('worker failed')
        with self.assertRaisesRegex(RuntimeError, 'worker failed'):
            semantic_solver._expand_batch([(parent, 'step 1 0', []), (parent, 'step 1 1', [])], 1)
        first.close.assert_called_once()
        second.close.assert_called_once()
        parent.close.assert_not_called()

    def test_push_box_macro_uses_exact_bound_box_position(self) -> None:
        sg = SemanticSubgoal(
            'room/push/1',
            'push_box',
            (15.0, 0.5, 0.0),
            radius=2.4,
            box_name='P_Box_1',
            stand_target=(0.0, 0.5, 0.0),
        )
        # Only prefix-colliding `P_Box_10` exists -> macro returns None (never pushes wrong box!).
        st_wrong = State(
            frame=360,
            deaths=0,
            checkpoints=0,
            finished=False,
            ball='Wood',
            at=(-2.0, 0.5, 0.0),
            velocity=(0.0, 0.0, 0.0),
            bodies={10: ('P_Box_10', (7.5, 0.5, 0.0))},
            next=None,
        )
        self.assertIsNone(_push_box_macro_commands(sg, st_wrong, 600))

        # Exact bound `P_Box_1` present -> emits align + push macro commands!
        st_right = State(
            frame=360,
            deaths=0,
            checkpoints=0,
            finished=False,
            ball='Wood',
            at=(-2.0, 0.5, 0.0),
            velocity=(0.0, 0.0, 0.0),
            bodies={1: ('P_Box_1', (7.5, 0.5, 0.0))},
            next=None,
        )
        cmds = _push_box_macro_commands(sg, st_right, 600)
        self.assertIsNotNone(cmds)
        assert cmds is not None
        self.assertEqual(len(cmds), 2)
        self.assertTrue(cmds[0].startswith('steer '))
        self.assertIn('push:', cmds[1])


@unittest.skipUnless(
    _live_ready(),
    'Set NMO_TEST_CLI, BALLANCE_GAME_DIR, and BALLANCE_ELEMENTS_DIR for live Stage 2 tests',
)
class Stage2LiveTests(unittest.TestCase):
    def test_authored_leg_hands_moving_world_to_sector_search(self) -> None:
        from ballance.autoplay.solve import SectorSearch
        from ballance.verify.semantic_solver import solve_level

        nmo, game = Nmo(NMO_BIN), Path(GAME_DIR)
        with tempfile.TemporaryDirectory() as td:
            folder = Path(td) / 'custom'
            route = {
                'schema_version': 1,
                'start': {'x': 0, 'z': 0, 'heading': '+x'},
                'sectors': [[{'road': 15}]],
            }
            route_build.build(route, folder, Path(ELEMENTS_DIR), 'MixedRoute')
            world = resolve_run_input(folder, nmo, game)
            goals = [
                SemanticSubgoal('author/entry', 'reach', (13.7, 1.4, 0.0)),
                SemanticSubgoal('author/exit', 'finish', (52.0, -2.0, 0.0)),
            ]
            result = solve_level(
                world, nmo, game, subgoals=goals, sector_search=SectorSearch(tries=3000, quick=True)
            )
            self.assertEqual(result['verdict'], 'PASS', result)
            first, second = result['subgoal_results']
            self.assertGreater(first['commands'], 0)
            self.assertGreater(first['nodes_used'], 0)
            self.assertEqual(second['search'], 'sector')
            self.assertGreater(second['tries_used'], 0)
            self.assertGreater(second['reached_frame'], first['reached_frame'])
            self.assertEqual(result['replay']['completed_subgoals'], [g.subgoal_id for g in goals])
            self.assertEqual(result['replay']['final_frame'], second['reached_frame'])
            self.assertTrue(result['replay']['finished'])
            self.assertEqual(result['replay']['deaths'], 0)

    def test_installed_file_and_number_share_bounded_scope_and_start_ball(self) -> None:
        from ballance.autoplay.solve import SectorSearch
        from ballance.verify.semantic_solver import solve_level

        nmo, game = Nmo(NMO_BIN), Path(GAME_DIR)
        for source in (13, game / '3D Entities/Level/Level_13.NMO'):
            result = solve_level(
                source, nmo, game, sector_search=SectorSearch(last=1), node_budget=0, max_frames=359
            )
            self.assertEqual(result['verdict'], 'INCONCLUSIVE (budget exhausted)')
            self.assertEqual(result['nodes_expanded'], 0)
            self.assertEqual(result['run_input']['ball'], 'Stone')
            self.assertEqual([g['kind'] for g in result['subgoals']], ['checkpoint'])
            self.assertIsNone(result['replay'])

    def test_live_resolved_run_input_retail_and_custom_project_and_trace_export(self) -> None:
        assert NMO_BIN is not None and GAME_DIR is not None and ELEMENTS_DIR is not None
        os.environ.setdefault('NMO_DATA_DIR', str(REPO_ROOT / 'data'))
        nmo = Nmo(NMO_BIN)
        game = Path(GAME_DIR)
        elem = Path(ELEMENTS_DIR)
        has_pool = supports_checkpoint_pool(nmo)

        with tempfile.TemporaryDirectory(prefix='s2-live-') as td:
            root = Path(td)

            # 1. Retail Level 1 solved via ResolvedRunInput(1) with a real subgoal + verified trace CSV!
            run_l1 = resolve_run_input(1, nmo, game)
            self.assertEqual(run_l1.source_kind, 'retail')
            self.assertEqual(run_l1.ball, 'Wood')
            # Get real forward road coordinate on Level 1 after a short move.
            probe_r = semantic_solver.replay_commands_fresh_world(
                nmo, game, run_l1.level_nmo, ['step 50 1']
            )
            self.assertTrue(probe_r['replay_verified'], probe_r)
            tgt = tuple(float(v) for v in probe_r['final_position'])
            l1_trace = root / 'l1_verified_trace.csv'
            res_l1 = solve_level_hierarchical(
                run_l1,
                nmo,
                game,
                workers=2 if has_pool else 1,
                node_budget=60,
                max_frames=900,
                subgoals=[SemanticSubgoal('l1/road', 'reach', tgt, radius=1.5)],
                require_finish=False,
                trace_csv=l1_trace,
            )
            self.assertEqual(res_l1['status'], 'passed', json.dumps(res_l1, indent=2))
            self.assertEqual(res_l1['nmo_sha256'], run_l1.nmo_sha256)
            self.assertTrue(res_l1['replay']['replay_verified'])
            self.assertTrue(l1_trace.is_file())
            self.assertGreater(l1_trace.stat().st_size, 50)

            # 2. Project with custom `route_sectors.json` starting ball (`Stone`) + `P_Modul_37` custom PH runtime!
            # Build a solvable 1-sector road + verify that ResolvedRunInput pins its digest & runs cleanly.
            pdir = root / 'proj_custom'
            route_custom = {
                'schema_version': 1,
                'name': 'Stage2Custom',
                'start': {'x': 0.0, 'z': 0.0, 'heading': '+x'},
                'sectors': [[{'road': 20}]],
            }
            self.assertEqual(route_build.build(route_custom, pdir, elem, 'Stage2Custom'), 0)
            # Mark sector 1 start ball as Stone in route_sectors.json and verify solver honors it automatically!
            sec_path = pdir / 'route_sectors.json'
            sec_doc = json.loads(sec_path.read_text(encoding='utf-8'))
            sec_doc[0]['ball'] = 'Stone'
            sec_path.write_text(json.dumps(sec_doc), encoding='utf-8')
            with self.assertRaisesRegex(ValueError, 'build record'):
                resolve_run_input(pdir, nmo, game)
            project.record(pdir, route_custom, [], True)

            res_proj = solve_level_hierarchical(
                pdir,
                nmo,
                game,
                workers=2 if has_pool else 1,
                node_budget=120,
                max_frames=2000,
            )
            self.assertEqual(res_proj['status'], 'passed', json.dumps(res_proj, indent=2))
            self.assertEqual(res_proj['run_input']['ball'], 'Stone')
            self.assertEqual(res_proj['replay']['final_ball'], 'Stone')
            self.assertTrue(res_proj['replay']['level_finished'])

            # 3. Single-command `probe` fast path in anti_cheese catches breach + confirms via fresh replay!
            inv = AntiCheeseInvariant(
                's2/ahead',
                'forbidden_zone',
                box=(15.0, 28.0, -3.0, 5.0, -5.0, 5.0),
                attract_point=(20.0, 0.5, 0.0),
            )
            fuzz_res = fuzz_anti_cheese(
                pdir,
                nmo,
                game,
                invariants=[inv],
                seed=1,
                episodes=4,
                steps_per_episode=6,
                step_frames=35,
                workers=2 if has_pool else 1,
            )
            self.assertEqual(fuzz_res['status'], 'failed', json.dumps(fuzz_res, indent=2))
            self.assertEqual(fuzz_res['verdict'], 'BREACHED')
            self.assertEqual(fuzz_res['run_input']['ball'], 'Stone')
            self.assertTrue(fuzz_res['breaches'][0]['replay_verified'])


if __name__ == '__main__':
    unittest.main()
