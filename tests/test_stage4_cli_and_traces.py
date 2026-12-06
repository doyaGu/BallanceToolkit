"""Stage 4 tests: unified CLI `solve SOURCE` / `solve --level N`, explicit `refine`,
verified continuous-replay CSV trace export (separated from command route JSON),
`preview --trace` & `export-scene --trace` integration, and legacy script/ctl compatibility.
"""

from __future__ import annotations

from contextlib import redirect_stderr, redirect_stdout
import csv
import io
import json
import os
from pathlib import Path
import sys
import tempfile
import unittest

APP_ROOT = Path(__file__).resolve().parents[1]
if str(APP_ROOT) not in sys.path:
    sys.path.insert(0, str(APP_ROOT))

from ballance import cli  # noqa: E402
from ballance.extract import release
from ballance.core.nmo import Nmo  # noqa: E402
from ballance.route import build as route_build  # noqa: E402
from ballance.runtime import extract_ball_trace_csv, supports_checkpoint_pool  # noqa: E402
from ballance.view.diagnostic_export import load_trace_points  # noqa: E402
from ballance.view.preview import render_preview_bundle  # noqa: E402
from ballance.extract.scene import SceneObject, Triangle  # noqa: E402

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


class Stage4OfflineUnitTests(unittest.TestCase):
    def test_solve_source_and_level_are_mutually_exclusive(self) -> None:
        err = io.StringIO()
        with redirect_stderr(err):
            rc_neither = cli.main(['solve', '--game', '/tmp', '--nmo', sys.executable])
        self.assertEqual(rc_neither, 2)
        self.assertIn('mutually exclusive', err.getvalue())

        err2 = io.StringIO()
        with redirect_stderr(err2):
            rc_both = cli.main(['solve', '/tmp', '--level', '1', '--game', '/tmp', '--nmo', sys.executable])
        self.assertEqual(rc_both, 2)
        self.assertIn('mutually exclusive', err2.getvalue())

    def test_refine_rejects_unverified_route_json_and_parses_legacy_ctl(self) -> None:
        with tempfile.TemporaryDirectory(prefix='s4-route-') as td:
            root = Path(td)
            unverified = root / 'unverified.json'
            unverified.write_text(
                json.dumps({'commands': ['step 20 1'], 'replay_verified': False}),
                encoding='utf-8',
            )
            with self.assertRaisesRegex(ValueError, 'unverified route JSON'):
                cli._load_verified_route_input(unverified, opening_len=2)

            verified = root / 'verified.json'
            verified.write_text(
                json.dumps(
                    {
                        'commands': ['step 20 1', 'steer 60 0 10,0'],
                        'replay_verified': True,
                        'run_input': {'nmo_sha256': 'abc123'},
                    }
                ),
                encoding='utf-8',
            )
            cmds, sha = cli._load_verified_route_input(verified, opening_len=2)
            self.assertEqual(cmds, ['step 20 1', 'steer 60 0 10,0'])
            self.assertEqual(sha, 'abc123')

            # Historical `.ctl` file: 2 opening lines + commands + trailing settle step!
            ctl = root / 'route.ctl'
            ctl.write_text('bodies 2\nstep 360 0\nstep 30 1\nsteer 40 0 5,0\nstep 300 0\n', encoding='utf-8')
            ctl_cmds, ctl_sha = cli._load_verified_route_input(ctl, opening_len=2)
            self.assertEqual(ctl_cmds, ['step 30 1', 'steer 40 0 5,0'])
            self.assertIsNone(ctl_sha)

    def test_extract_ball_trace_csv_feeds_export_scene_and_preview_and_rejects_json(self) -> None:
        with tempfile.TemporaryDirectory(prefix='s4-trace-') as td:
            root = Path(td)
            phys_log = root / 'physics.csv'
            with phys_log.open('w', encoding='utf-8', newline='') as f:
                w = csv.writer(f)
                w.writerow(
                    ['frame', 'id', 'name', *(f'm{i}' for i in range(16))]
                )
                # Non-ball piece ignored, frame < 360 ignored, Ball_Wood frames 360..362 kept
                w.writerow([100, 1, 'Ball_Wood', *([0.0] * 12), 0.0, 0.5, 0.0, 1.0])
                w.writerow([360, 2, 'P_Box_01', *([0.0] * 12), 5.0, 0.5, 5.0, 1.0])
                w.writerow([360, 1, 'Ball_Wood', *([0.0] * 12), 0.0, 0.5, 0.0, 1.0])
                w.writerow([361, 1, 'Ball_Wood', *([0.0] * 12), 1.5, 0.5, 0.0, 1.0])
                w.writerow([362, 1, 'Ball_Wood', *([0.0] * 12), 3.0, 0.5, 0.0, 1.0])

            out_csv = root / 'verified_trace.csv'
            count = extract_ball_trace_csv(phys_log, out_csv, min_frame=360)
            self.assertEqual(count, 3)

            # 1. Compatible with `export-scene --trace` (`load_trace_points`)!
            pts = load_trace_points(out_csv)
            self.assertEqual(len(pts), 3)
            self.assertAlmostEqual(pts[-1][0], 3.0, places=3)

            # 2. Compatible with `preview --trace` (`render_preview_bundle(trace_csv=...)`)!
            floor = SceneObject(
                'Floor',
                ['Phys_Floors'],
                [
                    Triangle('Floor_Top_Flat', ((-5, 0, -5), (10, 0, -5), (10, 0, 5)), None, None),
                    Triangle('Floor_Top_Flat', ((-5, 0, -5), (10, 0, 5), (-5, 0, 5)), None, None),
                ],
                (2.5, 0.0, 0.0),
            )
            man = render_preview_bundle(
                root,
                root / 'prev_out',
                Nmo(sys.executable),
                trace_csv=out_csv,
                scene=[floor],
            )
            self.assertEqual(man['trace_frames'], 3)
            self.assertTrue(Path(man['files']['overview']).is_file())

            # 3. Passing a command route JSON to `preview --trace` MUST fail clearly!
            bad_json = root / 'route.json'
            bad_json.write_text(json.dumps({'commands': ['step 10 1']}), encoding='utf-8')
            with self.assertRaisesRegex(ValueError, 'verified per-frame trajectory CSV'):
                render_preview_bundle(
                    root,
                    root / 'prev_bad',
                    Nmo(sys.executable),
                    trace_csv=bad_json,
                    scene=[floor],
                )

    def test_legacy_scripts_and_ctl_helpers_stay_compatible(self) -> None:
        scripts_dir = APP_ROOT / 'scripts'
        if str(scripts_dir) not in sys.path:
            sys.path.insert(0, str(scripts_dir))
        import ballance_autoplay  # type: ignore[import-not-found]
        import ballance_seek_level  # type: ignore[import-not-found]

        self.assertTrue(callable(ballance_autoplay.main))
        parsed = ballance_seek_level._parse_args(
            ['1', '--game', '/tmp/g', '--work', '/tmp/w', '--backend', 'pool', '--workers', '2']
        )
        self.assertEqual(parsed.level, 1)
        self.assertEqual(parsed.backend, 'pool')
        self.assertEqual(parsed.workers, 2)

        # By default: the pool where the nmo has it, a worker for each spare core,
        # several checkpoint states between sectors and several searches of each.
        parsed = ballance_seek_level._parse_args(['1', '--game', '/tmp/g', '--work', '/tmp/w'])
        self.assertEqual((parsed.backend, parsed.workers), ('auto', None))
        self.assertEqual((parsed.sector_beam, parsed.seeds), (3, 3))
        from unittest import mock
        for found in ('pool', 'fork'):
            args = ballance_seek_level._parse_args(['1', '--game', '/tmp/g', '--work', '/tmp/w'])
            with mock.patch.object(ballance_seek_level, 'resolve_backend', return_value=found):
                ballance_seek_level._resolve_backend(args, None)
            want = ballance_seek_level.default_workers() if found == 'pool' else 1
            self.assertEqual((args.backend, args.workers), (found, want))


@unittest.skipUnless(
    _live_ready(),
    'Set NMO_TEST_CLI, BALLANCE_GAME_DIR, and BALLANCE_ELEMENTS_DIR for live Stage 4 CLI tests',
)
class Stage4LiveCliTests(unittest.TestCase):
    def test_live_solve_source_refine_trace_preview_and_retail_level1_sector1(self) -> None:
        assert NMO_BIN is not None and GAME_DIR is not None and ELEMENTS_DIR is not None
        nmo = Nmo(NMO_BIN)
        has_pool = supports_checkpoint_pool(nmo)
        workers = '2' if has_pool else '1'

        with tempfile.TemporaryDirectory(prefix='s4-live-') as td:
            root = Path(td)

            # 1. `solve SOURCE --route-out --trace-csv` on a built project -> verified JSON + verified CSV!
            pdir = root / 'proj'
            route = {
                'schema_version': 1,
                'name': 'Stage4Proj',
                'start': {'x': 0.0, 'z': 0.0, 'heading': '+x'},
                'sectors': [[{'road': 15}]],
            }
            self.assertEqual(route_build.build(route, pdir, Path(ELEMENTS_DIR), 'Stage4Proj'), 0)

            route_json = root / 'proj_route.json'
            trace_csv = root / 'proj_trace.csv'
            buf = io.StringIO()
            with redirect_stdout(buf):
                rc = cli.main(
                    [
                        'solve',
                        str(pdir),
                        '--nmo',
                        NMO_BIN,
                        '--game',
                        GAME_DIR,
                        '--workers',
                        workers,
                        '--budget',
                        '120',
                        '--route-out',
                        str(route_json),
                        '--trace-csv',
                        str(trace_csv),
                        '--json',
                    ]
                )
            self.assertEqual(rc, 0, buf.getvalue())
            sout = json.loads(buf.getvalue())
            self.assertEqual(sout['strategy'], 'semantic_hierarchical')
            self.assertEqual(sout['verdict'], 'PASS')
            self.assertTrue(route_json.is_file())
            self.assertTrue(trace_csv.is_file())
            pts = load_trace_points(trace_csv)
            self.assertGreater(len(pts), 5)

            saved_doc = json.loads(route_json.read_text(encoding='utf-8'))
            self.assertTrue(saved_doc['objective']['require_finish'])
            self.assertEqual(saved_doc['objective']['subgoals'], sout['subgoals'])
            # A failed check must leave a previously verified CSV and the input bytes intact.
            input_path = pdir / 'Level_01.NMO'
            # A previous compressed release may already occupy the standard project output name.
            release.pack_release(pdir, input_path, nmo, compress=9)
            before = input_path.read_bytes()
            rejected = io.StringIO()
            with redirect_stdout(rejected):
                rc = cli.main(
                    [
                        'solve',
                        str(pdir),
                        '--nmo',
                        NMO_BIN,
                        '--game',
                        GAME_DIR,
                        '--route-out',
                        str(input_path),
                        '--json',
                    ]
                )
            self.assertNotEqual(rc, 0)
            self.assertEqual(input_path.read_bytes(), before)
            from ballance.verify.semantic_solver import SemanticSubgoal, replay_commands_fresh_world

            with self.assertRaisesRegex(ValueError, 'conflicts'):
                replay_commands_fresh_world(
                    nmo, Path(GAME_DIR), input_path, [], trace_csv=input_path
                )
            self.assertEqual(input_path.read_bytes(), before)
            prior_trace = trace_csv.read_bytes()
            missed = replay_commands_fresh_world(
                nmo,
                Path(GAME_DIR),
                input_path,
                [],
                subgoals=[SemanticSubgoal('unreachable', 'reach', (99999, 0, 0))],
                trace_csv=trace_csv,
            )
            self.assertFalse(missed['replay_verified'])
            self.assertEqual(trace_csv.read_bytes(), prior_trace)

            # Feed that verified CSV trace cleanly into `preview --trace`!
            pbuf = io.StringIO()
            with redirect_stdout(pbuf):
                rc_p = cli.main(
                    [
                        'preview',
                        str(pdir),
                        '-o',
                        str(root / 'preview_with_trace'),
                        '--nmo',
                        NMO_BIN,
                        '--trace',
                        str(trace_csv),
                        '--no-camera-overlay',
                        '--json',
                    ]
                )
            self.assertEqual(rc_p, 0, pbuf.getvalue())
            pout = json.loads(pbuf.getvalue())
            self.assertGreater(pout['trace_frames'], 5)

            # 2. `refine SOURCE --route <verified.json>` -> PASS + independent replay verified!
            ref_json = root / 'proj_refined.json'
            ref_csv = root / 'proj_refined_trace.csv'
            rbuf = io.StringIO()
            with redirect_stdout(rbuf):
                rc_r = cli.main(
                    [
                        'refine',
                        str(pdir),
                        '--route',
                        str(route_json),
                        '--nmo',
                        NMO_BIN,
                        '--game',
                        GAME_DIR,
                        '--workers',
                        workers,
                        '--passes',
                        '1',
                        '--beam',
                        '1',
                        '--route-out',
                        str(ref_json),
                        '--trace-csv',
                        str(ref_csv),
                        '--json',
                    ]
                )
            self.assertEqual(rc_r, 0, rbuf.getvalue())
            rout = json.loads(rbuf.getvalue())
            self.assertEqual(rout['verdict'], 'PASS')
            self.assertTrue(rout['replay']['replay_verified'])
            self.assertTrue(ref_json.is_file())
            self.assertTrue(ref_csv.is_file())

            # 3. `solve --level 1 --last 1 --quick` -> retail `autoplay.Solver` strategy + verified CSV!
            l1_json = root / 'l1_s1_route.json'
            l1_csv = root / 'l1_s1_trace.csv'
            l1buf = io.StringIO()
            with redirect_stdout(l1buf):
                rc_l1 = cli.main(
                    [
                        'solve',
                        '--level',
                        '1',
                        '--last',
                        '1',
                        '--tries',
                        '3000',
                        '--quick',
                        '--nmo',
                        NMO_BIN,
                        '--game',
                        GAME_DIR,
                        '--workers',
                        workers,
                        '--route-out',
                        str(l1_json),
                        '--trace-csv',
                        str(l1_csv),
                        '--json',
                    ]
                )
            self.assertEqual(rc_l1, 0, l1buf.getvalue())
            l1out = json.loads(l1buf.getvalue())
            self.assertEqual(l1out['strategy'], 'retail_autoplay_solver')
            self.assertEqual(l1out['verdict'], 'PASS')
            self.assertEqual(l1out['sectors_passed'], [1])
            self.assertTrue(l1out['replay']['replay_verified'])
            self.assertTrue(l1_json.is_file())
            self.assertTrue(l1_csv.is_file())
            self.assertGreater(len(load_trace_points(l1_csv)), 50)

            rbuf = io.StringIO()
            with redirect_stdout(rbuf):
                rc = cli.main(
                    [
                        'refine',
                        '--level',
                        '1',
                        '--route',
                        str(l1_json),
                        '--nmo',
                        NMO_BIN,
                        '--game',
                        GAME_DIR,
                        '--json',
                    ]
                )
            partial = json.loads(rbuf.getvalue())
            self.assertEqual(rc, 0, partial)
            self.assertTrue(partial['replay']['sector_completed'])
            self.assertFalse(partial['replay']['level_finished'])


if __name__ == '__main__':
    unittest.main()
