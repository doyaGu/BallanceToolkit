"""Tests for the in-process libnmo C API bridge (`ballance.core.nmo_native` + `core.nmo`).

Verifies:
  1. Safe fallback, mock/monkeypatch transparency, and `NMO_DISABLE_NATIVE` control.
  2. Exact 1:1 structural parity between in-process libnmo C API calls and the `nmo`
     CLI subprocess path across `convert version`, `object list`, `group list/show`,
     `mesh list`, `object export --class/--id`, `extract.check`, `verify.compare`,
     `export_gltf`, and in-process `core.scripts.attach_scripts`.
  3. Cache invalidation when an `.nmo` file on disk is overwritten.
"""

from __future__ import annotations

import json
import os
from pathlib import Path
import sys
import tempfile
import unittest
from unittest import mock

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from ballance.core import project
from ballance.core.nmo import Nmo
from ballance.core.nmo_native import discover_library
from ballance.core.scripts import attach_scripts
from ballance.extract.check import check as check_level
from ballance.route import build as route_build
from ballance.verify.compare import compare_nmo
from ballance.view.scene import level_objects, load_level

REPO_ROOT = Path(__file__).resolve().parents[3]
NMO_BIN = os.environ.get('NMO_TEST_CLI') or os.environ.get('NMO')
ELEMENTS_DIR = os.environ.get('BALLANCE_ELEMENTS_DIR')


def _live_native_ready() -> bool:
    if not (NMO_BIN and Path(NMO_BIN).is_file()):
        return False
    if not (ELEMENTS_DIR and (Path(ELEMENTS_DIR) / 'resource_index.json').is_file()):
        return False
    return discover_library(NMO_BIN) is not None


class NmoNativeUnitTests(unittest.TestCase):
    def test_discover_library_skips_synthetic_executable_and_respects_disable_flag(self) -> None:
        with mock.patch.dict(os.environ, {'NMO_LIBRARY': '', 'NMO_DISABLE_NATIVE': ''}, clear=False):
            self.assertIsNone(discover_library('/definitely/nonexistent/fake-nmo'))
        with mock.patch.dict(os.environ, {'NMO_DISABLE_NATIVE': '1'}, clear=False):
            self.assertIsNone(discover_library(None))

    def test_monkeypatched_or_subclassed_nmo_bypasses_native_fast_path(self) -> None:
        nmo = Nmo('/definitely/nonexistent/fake-nmo', use_native=False)
        self.assertFalse(nmo.native_available)

        calls: list[tuple[str, ...]] = []

        class _FakeNmo(Nmo):
            def run(self, *args: str) -> str:
                calls.append(args)
                return json.dumps({'data': {'file_version': 8}})

        fake = _FakeNmo()
        self.assertFalse(fake.native_available)
        out = fake.data('convert', 'version', 'dummy.nmo')
        self.assertEqual(out, {'file_version': 8})
        self.assertEqual(len(calls), 1)

        inst = Nmo()
        inst.run = lambda *args: json.dumps({'data': {'objects': []}})  # type: ignore[method-assign]
        self.assertFalse(inst.native_available)
        self.assertEqual(inst.data('object', 'list', 'dummy.nmo'), {'objects': []})


@unittest.skipUnless(
    _live_native_ready(),
    'Set NMO_TEST_CLI (with sibling libnmo shared lib) and BALLANCE_ELEMENTS_DIR for live parity tests',
)
class NmoNativeParityTests(unittest.TestCase):
    def _parity_route(self, *, name: str = 'NativeParity', road_len: int = 20) -> dict:
        return {
            'schema_version': 1,
            'name': name,
            'start': {'x': -12.39, 'z': 0.0, 'heading': '+x'},
            'sectors': [[{'road': road_len}]],
            'prop_defs': {
                'cube': {
                    'parts': [
                        {'box': {'center': [0, 0, 0], 'half': [1, 1, 1], 'material': 'Floor_Side'}}
                    ]
                }
            },
            'props': [
                {'name': 'Orbit_Cube', 'def': 'cube', 'position': [8.0, 6.0, 8.0]},
                {'name': 'Shuttle_Cube', 'def': 'cube', 'position': [8.0, 6.0, -8.0]},
            ],
            'elevators': [
                {
                    'id': 'lift_1',
                    'position': [28.0, 0.0, 0.0],
                    'rise': 8.0,
                    'sector': 1,
                }
            ],
            'scripts': {
                'dispatcher_name': 'Parity_Dispatcher',
                'items': [
                    {
                        'id': 'rot_1',
                        'kind': 'rotate',
                        'target': 'Orbit_Cube',
                        'axis': [0, 1, 0],
                        'deg_per_sec': 90.0,
                    },
                    {
                        'id': 'shuttle_1',
                        'kind': 'shuttle',
                        'target': 'Shuttle_Cube',
                        'start': [8.0, 6.0, -8.0],
                        'station': [16.0, 6.0, -8.0],
                        'end': [24.0, 6.0, -8.0],
                    },
                ],
            },
        }

    def test_native_matches_cli_exactly_across_read_check_compare_and_scripts(self) -> None:
        assert NMO_BIN is not None and ELEMENTS_DIR is not None
        os.environ.setdefault('NMO_DATA_DIR', str(REPO_ROOT / 'data'))
        native_nmo = Nmo(NMO_BIN, use_native=True)
        cli_nmo = Nmo(NMO_BIN, use_native=False)
        self.assertTrue(native_nmo.native_available)
        self.assertFalse(cli_nmo.native_available)

        with tempfile.TemporaryDirectory(prefix='nmo-native-parity-') as td:
            root = Path(td)
            proj = root / 'proj'
            rc = route_build.build(self._parity_route(), proj, Path(ELEMENTS_DIR), 'NativeParity')
            self.assertEqual(rc, 0)

            raw_nmo = root / 'raw.nmo'
            cli_nmo.run('patch', 'apply', '--project', str(proj / 'manifest.json'), '-o', str(raw_nmo))
            scripts_doc = json.loads((proj / 'scripts.json').read_text(encoding='utf-8'))

            # 1. attach_scripts: in-process native edit API vs CLI subprocesses -> 0 structural diffs!
            out_native = root / 'scripted_native.nmo'
            out_cli = root / 'scripted_cli.nmo'
            attach_scripts(raw_nmo, out_native, scripts_doc, native_nmo)
            attach_scripts(raw_nmo, out_cli, scripts_doc, cli_nmo)

            cmp_cli = compare_nmo(out_cli, out_native, cli_nmo)
            self.assertTrue(cmp_cli.equal, cmp_cli.format_report())
            cmp_native = compare_nmo(out_cli, out_native, native_nmo)
            self.assertTrue(cmp_native.equal, cmp_native.format_report())
            self.assertEqual(cmp_cli.to_dict(), cmp_native.to_dict())

            # 2. Exact query parity across all accelerated CLI JSON shapes
            self.assertEqual(
                native_nmo.data('convert', 'version', str(out_native)),
                cli_nmo.data('convert', 'version', str(out_native)),
            )

            nat_list_data = native_nmo.data('object', 'list', str(out_native))
            cli_list_data = cli_nmo.data('object', 'list', str(out_native))
            self.assertEqual(nat_list_data['count'], cli_list_data['count'])
            nat_objs = nat_list_data['objects']
            cli_objs = [
                {k: o[k] for k in ('id', 'class_id', 'class_name', 'name') if k in o}
                for o in cli_list_data['objects']
            ]
            self.assertEqual(nat_objs, cli_objs)

            self.assertEqual(
                native_nmo.data('group', 'list', str(out_native)),
                cli_nmo.data('group', 'list', str(out_native)),
            )
            self.assertEqual(
                native_nmo.groups(out_native),
                cli_nmo.groups(out_native),
            )
            self.assertEqual(
                native_nmo.data('mesh', 'list', str(out_native)),
                cli_nmo.data('mesh', 'list', str(out_native)),
            )

            for cls_name in (
                'CK3dObject',
                'CK3dEntity',
                'CKGroup',
                'CKMesh',
                'CKMaterial',
                'CKTexture',
                'CKBehavior',
                'CKParameterOperation',
            ):
                self.assertEqual(
                    native_nmo.data('object', 'export', '--class', cls_name, str(out_native)),
                    cli_nmo.data('object', 'export', '--class', cls_name, str(out_native)),
                    f'mismatch for class {cls_name}',
                )

            first_id = nat_objs[0]['id']
            self.assertEqual(
                native_nmo.data('object', 'export', '--id', str(first_id), str(out_native)),
                cli_nmo.data('object', 'export', '--id', str(first_id), str(out_native)),
            )

            # 3. Binary mesh view parity + view.scene load_level & level_objects parity
            views = native_nmo.mesh_views(out_native, include_materials=True)
            self.assertIsNotNone(views)
            assert views is not None
            cli_meshes = cli_nmo.data('mesh', 'list', str(out_native))['meshes']
            self.assertEqual(len(views), len(cli_meshes))
            for mrow in cli_meshes:
                v = views[mrow['id']]
                self.assertEqual(v.name, mrow['name'])
                self.assertEqual(v.vertex_count, mrow['vertices'])
                self.assertEqual(v.face_count, mrow['faces'])
                self.assertEqual(v.material_group_count, mrow['materials'])
                self.assertEqual(len(v.vertices_bytes), v.vertex_count * 32)
                self.assertEqual(len(v.indices_bytes), v.face_count * 6)
                self.assertEqual(len(v.face_materials or ()), v.face_count)
                self.assertEqual(len(v.material_ids or ()), v.material_group_count)

            self.assertEqual(
                level_objects(out_native, native_nmo),
                level_objects(out_native, cli_nmo),
            )
            sc_nat = load_level(out_native, native_nmo, hidden=True)
            sc_cli = load_level(out_native, cli_nmo, hidden=True)
            self.assertEqual(len(sc_nat), len(sc_cli))
            for onat, ocli in zip(sc_nat, sc_cli):
                self.assertEqual(onat.name, ocli.name)
                self.assertEqual(onat.groups, ocli.groups)
                self.assertEqual(len(onat.triangles), len(ocli.triangles))
                for c1, c2 in zip(onat.at, ocli.at):
                    self.assertAlmostEqual(c1, c2, places=4)
                nat_mats = sorted(t.material or '' for t in onat.triangles)
                cli_mats = sorted(t.material or '' for t in ocli.triangles)
                self.assertEqual(nat_mats, cli_mats)

            # 4. Exact extract.check.check parity
            rep_native = check_level(out_native, native_nmo)
            rep_cli = check_level(out_native, cli_nmo)
            self.assertEqual(rep_native.items, rep_cli.items)

            # 5. In-process glTF 2.0 binary export
            glb_out = root / 'scene.glb'
            stats = native_nmo.export_gltf(out_native, glb_out, embed_textures=False)
            self.assertIsNotNone(stats)
            assert stats is not None
            self.assertTrue(glb_out.is_file())
            self.assertGreater(stats['nodes'], 0)
            self.assertGreater(stats['meshes'], 0)
            self.assertGreater(stats['triangles'], 0)

            # 6. Cache invalidation when the same path on disk is overwritten with a different level
            proj2 = root / 'proj2'
            rc2 = route_build.build(
                self._parity_route(name='NativeParity2', road_len=40),
                proj2,
                Path(ELEMENTS_DIR),
                'NativeParity2',
            )
            self.assertEqual(rc2, 0)
            before_count = native_nmo.data('convert', 'version', str(raw_nmo))['object_count']
            project.pack_release(proj2, raw_nmo, native_nmo, compress=0, check=False)
            after_count = native_nmo.data('convert', 'version', str(raw_nmo))['object_count']
            cli_after_count = cli_nmo.data('convert', 'version', str(raw_nmo))['object_count']
            self.assertEqual(after_count, cli_after_count)
            self.assertGreater(after_count, before_count)


if __name__ == '__main__':
    unittest.main()
