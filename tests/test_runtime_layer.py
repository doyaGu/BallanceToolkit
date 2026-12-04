"""Stage 1 runtime layer tests: capability cache, ResolvedRunInput, camera axes, and staging."""

from __future__ import annotations

import json
import math
from pathlib import Path
import subprocess
import sys
import tempfile
import unittest
from unittest import mock

APP_ROOT = Path(__file__).resolve().parents[1]
if str(APP_ROOT) not in sys.path:
    sys.path.insert(0, str(APP_ROOT))

from ballance.core import project
from ballance.core.nmo import Nmo  # noqa: E402
from ballance.runtime import (  # noqa: E402
    DOWN,
    LEFT,
    RIGHT,
    UP,
    clear_capability_cache,
    resolve_backend,
    resolve_run_input,
    stage_runtime_files,
    supports_checkpoint_pool,
    validate_camera_axes,
    world_dir_to_key,
)
from ballance.runtime import control as runtime_control  # noqa: E402


class RuntimeLayerUnitTests(unittest.TestCase):
    def setUp(self) -> None:
        clear_capability_cache()

    def tearDown(self) -> None:
        clear_capability_cache()

    def test_supports_checkpoint_pool_caches_definitive_results_and_never_caches_errors(self) -> None:
        with tempfile.TemporaryDirectory(prefix='rt-cap-') as td:
            exe = Path(td) / 'fake_nmo'
            exe.write_text('#!/bin/sh\n', encoding='utf-8')
            nmo = Nmo(str(exe))

            harness_mock = mock.patch.object(runtime_control.harness, 'ensure', return_value=exe)
            harness_mock.start()
            self.addCleanup(harness_mock.stop)
            # 1. Transient timeout returns False and MUST NOT poison cache!
            with mock.patch.object(
                runtime_control.subprocess,
                'run',
                side_effect=subprocess.TimeoutExpired(['fake_nmo'], 5.0),
            ) as run_mock:
                self.assertFalse(supports_checkpoint_pool(nmo))
                self.assertEqual(run_mock.call_count, 1)

            ok_pool = subprocess.CompletedProcess(
                ['fake_nmo'],
                0,
                stderr='',
                stdout='{"id":1,"ok":true,"state":{"frame":0,"probe_backend":"checkpoint"}}\n{"id":2,"ok":true}\n',
            )
            with mock.patch.object(runtime_control.subprocess, 'run', return_value=ok_pool) as run_mock:
                self.assertTrue(supports_checkpoint_pool(nmo))
                self.assertTrue(supports_checkpoint_pool(nmo))
                self.assertEqual(run_mock.call_count, 1)

            # 3. Updating the binary (changing size/mtime) invalidates the cache!
            exe.write_text('#!/bin/sh\n# rebuilt without pool\n', encoding='utf-8')
            ok_no_pool = subprocess.CompletedProcess(
                ['fake_nmo'], 1, stdout='', stderr='Error: --pool requires native IVP checkpoints'
            )
            with mock.patch.object(runtime_control.subprocess, 'run', return_value=ok_no_pool) as run_mock:
                self.assertFalse(supports_checkpoint_pool(nmo))
                self.assertFalse(supports_checkpoint_pool(nmo))
                self.assertEqual(run_mock.call_count, 1)

            # 4. Unrecognized/transient CLI error is NOT cached as False.
            clear_capability_cache()
            bad_rc = subprocess.CompletedProcess(['fake_nmo'], 2, stdout='', stderr='dyld: Library not loaded')
            with mock.patch.object(runtime_control.subprocess, 'run', return_value=bad_rc) as run_mock:
                self.assertFalse(supports_checkpoint_pool(nmo))
                self.assertFalse(supports_checkpoint_pool(nmo))
                self.assertEqual(run_mock.call_count, 2)

            # 5. Check backend selection with and without fork support.
            with mock.patch.object(runtime_control.subprocess, 'run', return_value=ok_no_pool):
                with mock.patch.object(runtime_control, 'os', mock.Mock(spec=['mkfifo'])):
                    self.assertEqual(resolve_backend(nmo, 'auto'), 'fork')
                    self.assertEqual(resolve_backend(nmo, 'fork'), 'fork')
                with mock.patch.object(runtime_control, 'os', mock.Mock(spec=[])):
                    for backend in ('auto', 'fork'):
                        with self.assertRaisesRegex(RuntimeError, 'requires an nmo with checkpoint pool'):
                            resolve_backend(nmo, backend)
                with self.assertRaises(RuntimeError):
                    resolve_backend(nmo, 'pool')
            clear_capability_cache()
            with mock.patch.object(runtime_control.subprocess, 'run', return_value=ok_pool):
                self.assertEqual(resolve_backend(nmo, 'auto'), 'pool')
                self.assertEqual(resolve_backend(nmo, 'pool'), 'pool')
                with mock.patch.object(runtime_control, 'os', mock.Mock(spec=['mkfifo'])):
                    self.assertEqual(resolve_backend(nmo, 'fork'), 'fork')
            with self.assertRaises(ValueError):
                resolve_backend(nmo, 'invalid')

    def test_resolved_run_input_project_vs_bare_nmo_and_digest_pinning(self) -> None:
        with tempfile.TemporaryDirectory(prefix='rt-input-') as td:
            root = Path(td)
            game = root / 'game'
            lvl_dir = game / '3D Entities' / 'Level'
            lvl_dir.mkdir(parents=True)
            (lvl_dir / 'Level_01.NMO').write_bytes(b'RETAIL_L01')
            (lvl_dir / 'Level_13.NMO').write_bytes(b'RETAIL_L13')
            nmo = Nmo(sys.executable)

            # 1. Retail levels resolve start balls accurately (L1=Wood, L13=Stone).
            r1 = resolve_run_input(1, nmo, game)
            r13 = resolve_run_input(13, nmo, game)
            self.assertEqual(r1.source_kind, 'retail')
            self.assertEqual(r1.ball, 'Wood')
            self.assertEqual(r13.ball, 'Stone')
            self.assertFalse(r1.sidecar_trusted)
            r1.verify_pinned_digest()
            from ballance.runtime.run_input import check_output_paths

            asset = game / '3D Entities' / 'Balls.nmo'
            asset.write_bytes(b'game asset')
            alias = root / 'trace.csv'
            alias.hardlink_to(asset)
            with self.assertRaisesRegex(ValueError, 'conflicts'):
                check_output_paths([r1.level_nmo], alias, game=game)

            with self.assertRaises(ValueError):
                resolve_run_input(0, nmo, game)
            with self.assertRaises(ValueError):
                resolve_run_input(14, nmo, game)

            # 2. Project directory resolves custom PH runtime files, route_sectors starting ball, and sidecars.
            proj = root / 'proj'
            (proj / '3D Entities' / 'PH').mkdir(parents=True)
            lvl_file = proj / 'Level_01.NMO'
            lvl_file.write_bytes(b'PROJ_LEVEL_V1')
            (proj / '3D Entities' / 'Levelinit.nmo').write_bytes(b'CUSTOM_LEVELINIT')
            (proj / '3D Entities' / 'PH' / 'P_Modul_37_v1.nmo').write_bytes(b'CUSTOM_BRIDGE')
            (proj / 'native_dynamics.json').write_text(
                json.dumps(
                    {
                        'schema_version': 1,
                        'files': {
                            '3D Entities/Levelinit.nmo': 'sha1',
                            '3D Entities/PH/P_Modul_37_v1.nmo': 'sha2',
                        },
                    }
                ),
                encoding='utf-8',
            )
            (proj / 'route_sectors.json').write_text(
                json.dumps([{'sector': 1, 'ball': 'Wood'}, {'sector': 2, 'ball': 'Stone'}]),
                encoding='utf-8',
            )
            (proj / 'gameplay_semantics.json').write_text(json.dumps({'rooms': []}), encoding='utf-8')

            (proj / 'manifest.json').write_text('{"scenes":[]}', encoding='utf-8')
            project.record(proj, {}, [], False)
            rp = resolve_run_input(
                proj,
                nmo,
                game,
                sector=2,
                packed=(lvl_file, project.digest(lvl_file), project.inspect(proj)['build_id']),
            )
            self.assertEqual(rp.source_kind, 'project')
            self.assertEqual(rp.ball, 'Stone')
            self.assertTrue(rp.sidecar_trusted)
            self.assertEqual(rp.load_semantics(), {'rooms': []})
            self.assertEqual(
                [rel for rel, _ in rp.runtime_files],
                ['3D Entities/Levelinit.nmo', '3D Entities/PH/P_Modul_37_v1.nmo'],
            )
            # Staging copies custom runtime files into the run `--write` folder!
            work = root / 'staged'
            work.mkdir()
            stage_runtime_files(work, rp.runtime_files)
            self.assertEqual((work / '3D Entities' / 'Levelinit.nmo').read_bytes(), b'CUSTOM_LEVELINIT')
            self.assertEqual((work / '3D Entities' / 'PH' / 'P_Modul_37_v1.nmo').read_bytes(), b'CUSTOM_BRIDGE')

            # 3. Bare `.nmo` sitting next to sibling JSONs MUST NOT auto-trust sibling metadata!
            bare = resolve_run_input(lvl_file, nmo, game, sector=2)
            self.assertEqual(bare.source_kind, 'nmo')
            self.assertFalse(bare.sidecar_trusted)
            self.assertIsNone(bare.load_semantics())
            self.assertEqual(bare.runtime_files, ())
            self.assertEqual(bare.ball, 'Wood')
            self.assertTrue(bare.notes)

            rel, dependency = rp.runtime_files[-1]
            dependency.write_bytes(b'CHANGED')
            with self.assertRaisesRegex(ValueError, 'changed'):
                rp.verify_pinned_digest()
            with mock.patch.object(runtime_control.harness, 'ensure', return_value=lvl_file):
                with self.assertRaisesRegex(ValueError, 'changed'):
                    rp.stage(root / 'replay')
            dependency.write_bytes(b'CUSTOM_BRIDGE')
            sem_path = proj / 'gameplay_semantics.json'
            sem_path.write_text('{"rooms":["stale"]}', encoding='utf-8')
            with self.assertRaisesRegex(ValueError, 'changed'):
                rp.load_semantics()
            with self.assertRaisesRegex(ValueError, 'build record'):
                resolve_run_input(proj, nmo, game)
            # 4. Mutating `.nmo` after resolution MUST fail `verify_pinned_digest()`!
            lvl_file.write_bytes(b'TAMPERED_NMO')
            with self.assertRaises(ValueError):
                rp.verify_pinned_digest()

    def test_validate_camera_axes_and_world_dir_to_key(self) -> None:
        # Valid live Level 1 frame-360 camera basis: forward=(+1, 0), right=(0, -1).
        axes = validate_camera_axes((1.0, 0.0, 0.0, -1.0))
        self.assertEqual(axes, (1.0, 0.0, 0.0, -1.0))
        self.assertEqual(world_dir_to_key(1.0, 0.0, axes), UP)
        self.assertEqual(world_dir_to_key(-1.0, 0.0, axes), DOWN)
        self.assertEqual(world_dir_to_key(0.0, -1.0, axes), RIGHT)
        self.assertEqual(world_dir_to_key(0.0, 1.0, axes), LEFT)

        # Reject missing, NaN, zero, or collinear axes!
        self.assertIsNone(validate_camera_axes(None))
        self.assertIsNone(validate_camera_axes((math.nan, 0.0, 0.0, 1.0)))
        self.assertIsNone(validate_camera_axes((0.0, 0.0, 0.0, 1.0)))
        self.assertIsNone(validate_camera_axes((1.0, 0.0, 1.0, 0.0)))
        # Without a fallback, missing/degenerate axes return 0 (no wrong hardcoded direction).
        self.assertEqual(world_dir_to_key(1.0, 0.0, None), 0)
        self.assertEqual(world_dir_to_key(1.0, 0.0, (1.0, 0.0, 1.0, 0.0)), 0)
        # With an explicit last-valid fallback, uses the fallback cleanly.
        self.assertEqual(world_dir_to_key(1.0, 0.0, None, fallback=(1.0, 0.0, 0.0, -1.0)), UP)


if __name__ == '__main__':
    unittest.main()
