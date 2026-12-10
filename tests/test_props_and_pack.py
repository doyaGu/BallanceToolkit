"""Tests for SculptMesh, first-class route props/collision, and one-step pack_release."""

from __future__ import annotations

import json
import math
import os
import subprocess
import sys
import tempfile
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from ballance.core import project
from ballance.core.nmo import Nmo
from ballance.core.obj import read_obj
from ballance.extract import check as level_check
from ballance.kit.sculpt import SculptMesh, beveled_rect, build_from_spec
from ballance.route import build
from ballance.verify import geometry as verify_geometry
from ballance.extract import scene as view_scene

SCRIPTS_DIR = Path(__file__).resolve().parents[1] / 'scripts'


def _tri_area(points: list[tuple[float, float, float]]) -> float:
    a, b, c = points
    ux, uy, uz = b[0] - a[0], b[1] - a[1], b[2] - a[2]
    vx, vy, vz = c[0] - a[0], c[1] - a[1], c[2] - a[2]
    cx, cy, cz = uy * vz - uz * vy, uz * vx - ux * vz, ux * vy - uy * vx
    return 0.5 * math.sqrt(cx * cx + cy * cy + cz * cz)


def _assert_clean_obj(tc: unittest.TestCase, path: Path) -> list:
    tris = read_obj(path)
    tc.assertTrue(tris, f'{path.name} should not be empty')
    for tri in tris:
        tc.assertGreater(_tri_area(tri.points), 1e-9)
        tc.assertIsNotNone(tri.uvs)
        tc.assertIsNotNone(tri.normals)
        for nrm in tri.normals:
            tc.assertAlmostEqual(math.sqrt(sum(v * v for v in nrm)), 1.0, places=4)
    return tris


class SculptMeshTests(unittest.TestCase):
    def test_all_primitives_emit_clean_unit_normals_and_no_degenerate_tris(self):
        mesh = SculptMesh(uv_scale=0.2)
        mesh.box('Colums_blue', (0.0, 2.0, 0.0), (1.5, 2.0, 1.5), yaw_deg=45.0)
        mesh.cylinder('Colums_beige', (5.0, 0.0, 0.0), (5.0, -10.0, 0.0), 1.2, 0.8, sides=8)
        mesh.ring_prism('TowerRoof_Brim', 6.0, 7.2, 3.0, 4.5, segments=12)
        mesh.bipyramid('Laterne_Glas', (0.0, 10.0, 0.0), 1.2, 1.8, sides=6)
        mesh.arch('Colums_blue', (0.0, 4.0, 10.0), 6.0, 5.0, profile=(0.6, 0.7), segments=10)
        # Include a duplicate spine point to confirm sweep deduplicates cleanly.
        mesh.sweep(
            'Rail',
            [(0.0, 0.0, -8.0), (0.0, 0.0, -8.0), (0.0, 4.0, -8.0), (0.0, 8.0, -6.0)],
            beveled_rect(0.3, 0.3),
        )
        mesh.tunnel_shell(
            'Floor_Side',
            (10.0, 0.0, 0.0),
            (10.0, 0.0, 20.0),
            half_width=5.0,
            wall_height=3.0,
            arch_height=4.0,
            thickness=0.8,
            segments=8,
        )
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp) / 'sculpt.obj'
            faces = mesh.write(path)
            tris = _assert_clean_obj(self, path)
            self.assertEqual(len(tris), faces)
            self.assertEqual(len(mesh.boxes), faces)
            self.assertEqual(
                mesh.materials,
                {
                    'Colums_blue',
                    'Colums_beige',
                    'TowerRoof_Brim',
                    'Laterne_Glas',
                    'Rail',
                    'Floor_Side',
                },
            )

    def test_build_from_spec_supports_all_declarative_kinds(self):
        mesh = build_from_spec(
            [
                {
                    'box': {
                        'center': [0, 1, 0],
                        'half': [1, 1, 1],
                        'yaw': 30,
                        'material': 'Floor_Side',
                    }
                },
                {
                    'cylinder': {
                        'from': [4, 0, 0],
                        'to': [4, 5, 0],
                        'radius': [0.8, 0.5],
                        'material': 'Rail',
                    }
                },
                {
                    'ring': {
                        'y_bottom': 0,
                        'y_top': 1,
                        'r_in': 2,
                        'r_out': 3,
                        'material': 'TowerRoof_Brim',
                    }
                },
                {
                    'bipyramid': {
                        'center': [0, 5, 0],
                        'radius': 0.8,
                        'half_height': 1.2,
                        'material': 'Laterne_Glas',
                    }
                },
                {
                    'arch': {
                        'center': [0, 2, 8],
                        'span_radius': 5,
                        'height': 4,
                        'material': 'Colums_blue',
                    }
                },
                {
                    'sweep': {
                        'spine': [[0, 0, -4], [0, 4, -4]],
                        'profile': [0.3, 0.3],
                        'material': 'Rail',
                    }
                },
                {
                    'tunnel': {
                        'from': [12, 0, 0],
                        'to': [12, 0, 10],
                        'half_width': 4,
                        'material': 'Colums_blue',
                    }
                },
            ]
        )
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp) / 'spec.obj'
            mesh.write(path)
            _assert_clean_obj(self, path)


class RoutePropsTests(unittest.TestCase):
    def _base_route(self, **extra) -> dict:
        route = {
            'start': {'heading': '+x'},
            'sectors': [[{'road': 20}, {'area': [15, 15]}, {'road': 10}]],
        }
        route.update(extra)
        return route

    def test_prop_defs_share_mesh_auto_add_materials_and_resolve_collision_groups(self):
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            ext_mesh = SculptMesh()
            ext_mesh.box('TowerRoof_Brim', (0.0, 0.0, 0.0), (1.0, 1.0, 1.0))
            ext_path = root / 'Beacon.obj'
            ext_mesh.write(ext_path)

            route = self._base_route(
                prop_defs={
                    'Station_Arch': {
                        'parts': [
                            {
                                'arch': {
                                    'center': [0, 6, 0],
                                    'span_radius': 10,
                                    'height': 6,
                                    'profile': [0.8, 0.8],
                                    'segments': 10,
                                    'material': 'Colums_blue',
                                }
                            },
                            {
                                'bipyramid': {
                                    'center': [0, 13.5, 0],
                                    'radius': 0.8,
                                    'half_height': 1.2,
                                    'material': 'Laterne_Glas',
                                }
                            },
                        ]
                    },
                    'Ext_Beacon': {'obj': 'Beacon.obj'},
                },
                props=[
                    {'name': 'Arch_01', 'def': 'Station_Arch', 'position': [10, 0, 0], 'turn': 90},
                    {'name': 'Arch_02', 'def': 'Station_Arch', 'position': [20, 0, 0], 'turn': 90},
                    {'name': 'Beacon_01', 'def': 'Ext_Beacon', 'position': [10, 12, 18]},
                    {'name': 'Beacon_02', 'def': 'Ext_Beacon', 'position': [20, 12, 18]},
                    {
                        'name': 'Tunnel_Wall_L',
                        'parts': [
                            {
                                'box': {
                                    'center': [10, 2, -6],
                                    'half': [5, 2, 0.5],
                                    'material': 'Floor_Side',
                                }
                            }
                        ],
                        'collision': 'railing',
                    },
                    {
                        'name': 'Service_Deck',
                        'parts': [
                            {
                                'box': {
                                    'center': [10, -2, -20],
                                    'half': [4, 1, 4],
                                    'material': 'Floor_Top_Flat',
                                }
                            }
                        ],
                        'collision': 'floor',
                    },
                    {
                        'name': 'Wood_Bumper',
                        'parts': [
                            {
                                'box': {
                                    'center': [10, -2, 20],
                                    'half': [3, 1, 1],
                                    'material': 'Floor_Side',
                                }
                            }
                        ],
                        'collision': 'wood',
                    },
                    {
                        'name': 'Hidden_Stopper',
                        'parts': [
                            {
                                'box': {
                                    'center': [10, -6, 20],
                                    'half': [2, 1, 1],
                                    'material': 'Floor_Side',
                                }
                            }
                        ],
                        'collision': 'stopper',
                        'visible': False,
                    },
                ],
            )
            route_path = root / 'route.json'
            route_path.write_text(json.dumps(route), encoding='utf-8')
            out = root / 'level'
            self.assertEqual(build.build(route_path, out, None, 'MetroTest'), 0)

            manifest = json.loads((out / 'manifest.json').read_text(encoding='utf-8'))
            by_name = {obj['name']: obj for obj in manifest['scenes'][0]['objects']}
            # Repeated prop_defs share one CKMesh via mesh.of.
            self.assertEqual(by_name['Arch_01']['mesh'], {'obj': 'Prop_Station_Arch.obj'})
            self.assertEqual(by_name['Arch_02']['mesh'], {'of': 'Arch_01'})
            self.assertEqual(by_name['Beacon_01']['mesh'], {'obj': 'Prop_Beacon.obj'})
            self.assertEqual(by_name['Beacon_02']['mesh'], {'of': 'Beacon_01'})
            # Collision + sound + shadow groups match Ballance rules.
            self.assertEqual(by_name['Arch_01']['groups'], [])
            self.assertEqual(
                by_name['Tunnel_Wall_L']['groups'], ['Phys_FloorRails', 'Sound_HitID_03']
            )
            self.assertEqual(
                by_name['Service_Deck']['groups'],
                ['Phys_Floors', 'Sound_RollID_01', 'Sound_HitID_01', 'Shadow'],
            )
            self.assertEqual(
                by_name['Wood_Bumper']['groups'],
                ['Phys_Floors', 'Sound_RollID_02', 'Sound_HitID_02', 'Shadow'],
            )
            self.assertEqual(by_name['Hidden_Stopper']['groups'], ['Phys_FloorStopper'])
            self.assertIs(by_name['Hidden_Stopper'].get('visible'), False)
            # Materials used by props are auto-added to manifest.materials.
            mat_names = {m['name'] for m in manifest['materials']}
            self.assertTrue({'Colums_blue', 'Laterne_Glas', 'TowerRoof_Brim'} <= mat_names)
            # Build record & scene loader & geometry verifier all stay green.
            self.assertEqual(project.inspect(out)['status'], 'passed')
            self.assertTrue((out / 'props.json').is_file())
            loaded = view_scene.load_project(out, hidden=True)
            loaded_names = {o.name for o in loaded}
            self.assertTrue({'Arch_01', 'Arch_02', 'Beacon_02', 'Tunnel_Wall_L'} <= loaded_names)
            self.assertEqual(verify_geometry.check(loaded), [])

            # Incremental rebuild after editing only props reuses all sector meshes.
            route['props'].append(
                {'name': 'Arch_03', 'def': 'Station_Arch', 'position': [25, 0, 0], 'turn': 90}
            )
            route_path.write_text(json.dumps(route), encoding='utf-8')
            self.assertEqual(build.build(route_path, out, None, 'MetroTest', incremental=True), 0)
            rebuild = json.loads((out / 'rebuild.json').read_text(encoding='utf-8'))
            self.assertEqual(rebuild['reused_sectors'], [1])
            self.assertEqual(rebuild['rebuilt_sectors'], [])

    def test_decorative_prop_intruding_on_ball_clearance_is_rejected(self):
        route = self._base_route(
            props=[
                {
                    'name': 'Blocking_Pillar',
                    'parts': [
                        {
                            'box': {
                                'center': [10, 1.5, 0],
                                'half': [1, 2, 1],
                                'material': 'Colums_blue',
                            }
                        }
                    ],
                }
            ]
        )
        with tempfile.TemporaryDirectory() as tmp:
            with self.assertRaisesRegex(ValueError, 'Blocking_Pillar.*intrudes'):
                build.build(route, Path(tmp) / 'level', None, 'Blocked')
            # Explicit clearance: "allow" permits intentional placement.
            route['props'][0]['clearance'] = 'allow'
            self.assertEqual(build.build(route, Path(tmp) / 'level_ok', None, 'Allowed'), 0)

    def test_rejects_unknown_material_and_bad_external_obj(self):
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            bad_obj = root / 'bad.obj'
            bad_obj.write_text(
                'usemtl Floor_Side\nv 0 0 0\nv 1 0 0\nv 0 0 1\nvn 0 2 0\nf 1//1 2//1 3//1\n',
                encoding='utf-8',
            )
            route = self._base_route(
                props=[{'name': 'Bad_Nrm', 'obj': str(bad_obj), 'position': [10, 20, 20]}]
            )
            with self.assertRaisesRegex(ValueError, 'non-unit vertex normal'):
                build.build(route, root / 'out1', None, 'BadNrm')

            bad_mat_route = self._base_route(
                props=[
                    {
                        'name': 'Bad_Mat',
                        'parts': [
                            {
                                'box': {
                                    'center': [10, 20, 20],
                                    'half': [1, 1, 1],
                                    'material': 'NotARealMat',
                                }
                            }
                        ],
                    }
                ]
            )
            with self.assertRaisesRegex(ValueError, 'unknown Ballance material'):
                build.build(bad_mat_route, root / 'out2', None, 'BadMat')


class PackReleaseTests(unittest.TestCase):
    @unittest.skipUnless(os.environ.get('NMO_TEST_CLI'), 'requires NMO_TEST_CLI')
    def test_one_step_build_and_pack_cli_compresses_validates_and_shares_meshes(self):
        nmo_cli = os.environ['NMO_TEST_CLI']
        route = {
            'start': {'heading': '+x'},
            'sectors': [[{'road': 20}, {'area': [15, 15]}, {'road': 10}]],
            'prop_defs': {
                'Metro_Rib': {
                    'parts': [
                        {
                            'arch': {
                                'center': [0, 5, 0],
                                'span_radius': 10,
                                'height': 6,
                                'profile': [0.7, 0.7],
                                'segments': 10,
                                'material': 'Colums_blue',
                            }
                        }
                    ]
                }
            },
            'props': [
                {'name': 'Rib_01', 'def': 'Metro_Rib', 'position': [8, 0, 0], 'turn': 90},
                {'name': 'Rib_02', 'def': 'Metro_Rib', 'position': [16, 0, 0], 'turn': 90},
                {
                    'name': 'Platform_Guard',
                    'parts': [
                        {
                            'box': {
                                'center': [12, 1.5, -6],
                                'half': [6, 1.5, 0.5],
                                'material': 'Floor_Side',
                            }
                        }
                    ],
                    'collision': 'railing',
                },
            ],
        }
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            route_path = root / 'metro.json'
            route_path.write_text(json.dumps(route), encoding='utf-8')
            out_dir = root / 'build'
            packed = root / 'release' / 'Metro.nmo'

            # Stand-in builds have expected marker/SkyLayer warnings, so --strict-check
            # must reject and leave the target path untouched (atomic staging).
            res_strict = subprocess.run(
                [
                    sys.executable,
                    str(SCRIPTS_DIR / 'ballance_build_level.py'),
                    str(route_path),
                    str(out_dir),
                    '--name',
                    'Metro',
                    '--pack',
                    str(packed),
                    '--compress',
                    '9',
                    '--strict-check',
                    '--nmo',
                    nmo_cli,
                ],
                capture_output=True,
                text=True,
                check=False,
             encoding='utf-8', errors='replace')
            self.assertNotEqual(res_strict.returncode, 0)
            self.assertFalse(packed.exists())

            # Without --strict-check, stand-in builds with 0 errors pack cleanly.
            res = subprocess.run(
                [
                    sys.executable,
                    str(SCRIPTS_DIR / 'ballance_build_level.py'),
                    str(route_path),
                    str(out_dir),
                    '--name',
                    'Metro',
                    '--pack',
                    str(packed),
                    '--compress',
                    '9',
                    '--nmo',
                    nmo_cli,
                ],
                capture_output=True,
                text=True,
                check=False,
             encoding='utf-8', errors='replace')
            self.assertEqual(res.returncode, 0, res.stdout + res.stderr)
            self.assertTrue(packed.is_file())

            # Also verify standalone ballance_pack_level.py with --compress 0 vs 9.
            raw = root / 'release' / 'Metro_raw.nmo'
            res_raw = subprocess.run(
                [
                    sys.executable,
                    str(SCRIPTS_DIR / 'ballance_pack_level.py'),
                    str(out_dir),
                    '-o',
                    str(raw),
                    '--compress',
                    '0',
                    '--json',
                    '--nmo',
                    nmo_cli,
                ],
                capture_output=True,
                text=True,
                check=False,
             encoding='utf-8', errors='replace')
            self.assertEqual(res_raw.returncode, 0, res_raw.stdout + res_raw.stderr)
            info = json.loads(res_raw.stdout)
            self.assertEqual(info['errors'], 0)
            self.assertLess(packed.stat().st_size, raw.stat().st_size)

            nmo = Nmo(nmo_cli)
            self.assertEqual(nmo.data('convert', 'version', str(packed))['file_version'], 8)
            report = level_check.check(packed, nmo)
            self.assertEqual(report.count('error'), 0, report.items)
            # Rib_01 and Rib_02 share one CKMesh in the packed NMO.
            meshes = nmo.data('mesh', 'list', str(packed))['meshes']
            objs = nmo.data('object', 'export', '--class', 'CK3dObject', str(packed))['objects']
            self.assertLess(len(meshes), len(objs))


if __name__ == '__main__':
    unittest.main()
