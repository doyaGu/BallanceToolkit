"""Regressions for P1/P2 toolchain fixes: rails, SkyLayer, mesh sharing, fall zones, check gates."""

from __future__ import annotations

import json
import math
import os
import sys
import tempfile
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from ballance.core.nmo import Nmo, matrix_of
from ballance.core.obj import Mesh, read_obj, write_box
from ballance.extract import check as level_check
from ballance.game.resources import resource
from ballance.kit import sculpt
from ballance.kit.floors import Floors
from ballance.kit.rails import Beam, Rails, Ring
from ballance.route import (
    assets as route_assets,
    build,
    falls,
    incremental,
    layout as route_layout,
    manifest as route_manifest,
    props as route_props,
)
from ballance.view import scene as view_scene


def _area(points: list[tuple[float, float, float]]) -> float:
    a, b, c = points
    ux, uy, uz = b[0] - a[0], b[1] - a[1], b[2] - a[2]
    vx, vy, vz = c[0] - a[0], c[1] - a[1], c[2] - a[2]
    cx, cy, cz = uy * vz - uz * vy, uz * vx - ux * vz, ux * vy - uy * vx
    return 0.5 * math.sqrt(cx * cx + cy * cy + cz * cz)


class RailAndUndersideGeometryTests(unittest.TestCase):
    def test_hairpin_produces_no_degenerate_triangles(self):
        route = {
            'start': {'heading': '+x'},
            'sectors': [
                [
                    {'road': 10},
                    {'rail': 20},
                    {'rail_turn': 'right', 'hairpin': True},
                    {'rail': 20},
                    {'road': 10},
                ]
            ],
        }
        with tempfile.TemporaryDirectory() as tmp:
            out = Path(tmp)
            self.assertEqual(build.build(route, out, None, 'Hairpin'), 0)
            tris = read_obj(out / 'rails1.obj')
            self.assertTrue(tris)
            degen = [t for t in tris if _area(t.points) <= 1e-9]
            self.assertEqual(len(degen), 0)

    def test_rails_deduplicates_identical_rings_and_keeps_unit_cap_normals(self):
        rails = Rails()
        r0 = Ring(0.0, 0.0, 0.0, 1.0, 0.0)
        r1 = Ring(0.0, 0.0, 0.0, 1.0, 0.0)
        r2 = Ring(10.0, 0.0, 0.0, 1.0, 0.0)
        rails.runs.append([r0, r1, r2])
        rails.runs.append(Beam([r0, r1, r2]))
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp) / 'rails.obj'
            rails.write(path)
            tris = read_obj(path)
            self.assertTrue(tris)
            self.assertEqual([t for t in tris if _area(t.points) <= 1e-9], [])
            for t in tris:
                for n in t.normals:
                    self.assertAlmostEqual(math.sqrt(sum(v * v for v in n)), 1.0, places=5)

    def test_underside_mesh_skips_degenerate_triangles(self):
        obj = '\n'.join(
            [
                'usemtl Floor_Top_Flat',
                'v 0 0 0',
                'v 0 0 0',
                'v 2 0 0',
                'vn 0 1 0',
                'f 1//1 2//1 3//1',
                'v 0 0 0',
                'v 2 0 0',
                'v 0 0 2',
                'f 4//1 5//1 6//1',
            ]
        )
        with tempfile.TemporaryDirectory() as tmp:
            src, dst = Path(tmp) / 'src.obj', Path(tmp) / 'under.obj'
            src.write_text(obj + '\n', encoding='utf-8')
            self.assertTrue(route_manifest.underside_mesh(src, dst))
            tris = read_obj(dst)
            self.assertEqual(len(tris), 1)
            self.assertGreater(_area(tris[0].points), 1.0)


class ManifestSharingAndSkyLayerTests(unittest.TestCase):
    def test_skylayer_hidden_and_repeated_meshes_share_via_mesh_of(self):
        route = {
            'start': {'heading': '+x'},
            'sectors': [
                [
                    {'road': 10},
                    {
                        'area': [25, 25],
                        'elements': [
                            {'kind': 'P_Extra_Point', 'at': [5, 0]},
                            {'kind': 'P_Extra_Point', 'at': [15, 0]},
                        ],
                    },
                    {'road': 10},
                ],
                [{'road': 10}],
            ],
        }
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            out = root / 'level'
            self.assertEqual(build.build(route, out, None, 'Sharing'), 0)
            manifest = json.loads((out / 'manifest.json').read_text(encoding='utf-8'))
            self.assertEqual(manifest['document']['kind'], 'objects')
            objects = manifest['scenes'][0]['objects']
            by_name = {o['name']: o for o in objects}
            # Repeated fallback markers all share the first owner's marker.obj via mesh.of.
            self.assertEqual(by_name['P_Extra_Point_01']['mesh'], {'of': 'PS_FourFlames_01'})
            self.assertEqual(by_name['P_Extra_Point_02']['mesh'], {'of': 'PS_FourFlames_01'})
            self.assertEqual(by_name['PR_Resetpoint_02']['mesh'], {'of': 'PS_FourFlames_01'})
            # Consumers (view.scene.load_project and falls) resolve mesh.of cleanly.
            loaded = view_scene.load_project(out, hidden=True)
            loaded_names = {o.name for o in loaded}
            self.assertIn('P_Extra_Point_02', loaded_names)
            self.assertIn('PR_Resetpoint_02', loaded_names)
            self.assertTrue(falls.floor_points(objects, out))
            self.assertTrue(falls.surface_cells(objects, out, 25))

            # Distinct element meshes share per kind, and SkyLayer is saved hidden.
            sky_dir = root / 'sky'
            sky_dir.mkdir()
            lay = route_layout.Layout(route)
            ass = route_assets.Assets(sky_dir, [], [], None)
            for kind in ('SkyLayer', 'P_Extra_Point', 'PR_Resetpoint'):
                ass.meshes[kind] = f'{kind}.obj'
                write_box(sky_dir / f'{kind}.obj', (-10, 10, -1, 1, -10, 10))
            sky_manifest = route_manifest.build_manifest([], ass, lay, 'SkyTest', [], [])
            sky_by_name = {o['name']: o for o in sky_manifest['scenes'][0]['objects']}
            self.assertIs(sky_by_name['SkyLayer'].get('visible'), False)
            self.assertEqual(sky_by_name['P_Extra_Point_02']['mesh'], {'of': 'P_Extra_Point_01'})
            self.assertEqual(sky_by_name['PR_Resetpoint_02']['mesh'], {'of': 'PR_Resetpoint_01'})

            if os.environ.get('NMO_TEST_CLI'):
                nmo = Nmo(os.environ['NMO_TEST_CLI'])
                lvl = out / 'Level_01.NMO'
                nmo.run('patch', 'apply', '--project', str(out / 'manifest.json'), '-o', str(lvl))
                meshes = nmo.data('mesh', 'list', str(lvl))['meshes']
                objs = nmo.data('object', 'export', '--class', 'CK3dObject', str(lvl))['objects']
                self.assertLess(len(meshes), len(objs))
                report = level_check.check(lvl, nmo)
                self.assertEqual(report.count('error'), 0, report.items)
                self.assertNotIn(
                    'shared_shadow_mesh',
                    {item['code'] for item in report.items},
                    report.items,
                )

    def test_shadow_objects_never_share_meshes_and_overpasses_split_floor_chunks(self):
        # Multiple checkpoints share Floor_Checkpoint.obj in assets, and a helix returns
        # vertically above its entry floor: Shadow objects must own independent meshes,
        # and stacked decks must split into separate sector1*.obj floor objects.
        authored = {
            'start': {'heading': '+x'},
            'sectors': [
                [
                    {'road': 10},
                    {'rail_path': {'segments': [{'arc': {'radius': 20, 'angle': 360, 'rise': 12}}]}},
                    {'road': 10},
                ],
                [{'road': 10}],
                [{'road': 10}],
            ],
        }
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            out = root / 'helix_cp'
            self.assertEqual(build.build(authored, out, None, 'ShadowSafety'), 0)
            manifest = json.loads((out / 'manifest.json').read_text(encoding='utf-8'))
            objects = manifest['scenes'][0]['objects']
            # 1) Zero Shadow-group objects use mesh.of
            shadow_objs = [o for o in objects if 'Shadow' in o.get('groups', [])]
            self.assertGreaterEqual(len(shadow_objs), 4)
            for obj in shadow_objs:
                self.assertIn('obj', obj['mesh'], f'{obj["name"]} must not share a Shadow CKMesh')
                self.assertNotIn('of', obj['mesh'])
            # Non-Shadow repeated markers still share via mesh.of
            by_name = {o['name']: o for o in objects}
            self.assertIn('of', by_name['PR_Resetpoint_02']['mesh'])
            # 2) Sector 1 floor split into >= 2 non-overlapping Shadow chunks
            s1_floors = [o for o in shadow_objs if o['name'].startswith('A01_Floor_')]
            self.assertGreaterEqual(len(s1_floors), 2)
            # 3) Incremental rebuild preserves all split floor chunks cleanly
            self.assertEqual(build.build(authored, out, None, 'ShadowSafety', incremental=True), 0)
            manifest2 = json.loads((out / 'manifest.json').read_text(encoding='utf-8'))
            s1_floors2 = [
                o['name']
                for o in manifest2['scenes'][0]['objects']
                if o['name'].startswith('A01_Floor_')
            ]
            self.assertEqual([o['name'] for o in s1_floors], s1_floors2)

            # 4) Explicit duplicated Shadow assets (e.g. Floor_Checkpoint) never emit mesh.of
            cp_dir = root / 'cp_assets'
            cp_dir.mkdir()
            lay = route_layout.Layout(authored)
            ass = route_assets.Assets(cp_dir, [], [], None)
            ass.meshes['Floor_Checkpoint'] = 'Floor_Checkpoint.obj'
            write_box(cp_dir / 'Floor_Checkpoint.obj', (-5, 5, -5, 0, -5, 5))
            cp_manifest = route_manifest.build_manifest([], ass, lay, 'CPTest', [], [])
            cp_floors = [
                o for o in cp_manifest['scenes'][0]['objects']
                if o['name'] in ('A02_Floor_01', 'A03_Floor_01')
            ]
            self.assertEqual(len(cp_floors), 2)
            for obj in cp_floors:
                self.assertEqual(obj['mesh'], {'obj': 'Floor_Checkpoint.obj'})

            if os.environ.get('NMO_TEST_CLI'):
                nmo = Nmo(os.environ['NMO_TEST_CLI'])
                lvl = out / 'Level_01.NMO'
                nmo.run('patch', 'apply', '--project', str(out / 'manifest.json'), '-o', str(lvl))
                report = level_check.check(lvl, nmo)
                self.assertEqual(report.count('error'), 0, report.items)
                self.assertNotIn(
                    'shared_shadow_mesh',
                    {item['code'] for item in report.items},
                    report.items,
                )

    def test_fall_boxes_chooses_optimal_axis_merge_preserving_volume(self):
        # Two adjacent columns at different depths along X: Z-first merge uses fewer boxes.
        pts = [(10, 0, z) for z in range(0, 125, 25)] + [(35, -10, z) for z in range(0, 125, 25)]
        lows = {(int(x // 25), int(z // 25)): y for x, y, z in pts}
        tops = {t: math.floor((y - 18) / 5) * 5 for t, y in lows.items()}
        for (i, j), top in list(tops.items()):
            for di in (-1, 0, 1):
                for dj in (-1, 0, 1):
                    if (i + di, j + dj) not in lows:
                        tops[(i + di, j + dj)] = min(tops.get((i + di, j + dj), math.inf), top)
        bx = falls._merge_tiles(tops, 25, 35, swap_axes=False)
        bz = falls._merge_tiles(tops, 25, 35, swap_axes=True)
        self.assertLess(len(bz), len(bx))
        boxes = falls.fall_boxes(pts, tile_size=25, clearance=18, depth=35, quantum=5, margin=60)
        self.assertEqual(len(boxes), len(bz) + 1)
        vol = lambda bs: sum((b[1] - b[0]) * (b[3] - b[2]) * (b[5] - b[4]) for b in bs)
        self.assertAlmostEqual(vol(bx), vol(bz))


class CheckLevelGateTests(unittest.TestCase):
    def _mock_nmo(self, **overrides):
        identity = '(1, 0, 0, 0; 0, 1, 0, 0; 0, 0, 1, 0; 0, 0, 0, 1)'
        start_reset = '(1, 0, 0, 0; 0, 1, 0, 0; 0, 0, 1, 0; 0, 3.5, 0, 1)'
        moved = '(1, 0, 0, 0; 0, 1, 0, 0; 0, 0, 1, 0; 10, 0, 0, 1)'
        cp_reset = '(1, 0, 0, 0; 0, 1, 0, 0; 0, 0, 1, 0; 10, 3.5, 0, 1)'
        state = {
            'file_version': 8,
            'objects': [
                {'id': 1, 'name': 'PS_FourFlames_01', 'class_name': 'CK3dObject'},
                {'id': 2, 'name': 'PE_Balloon_01', 'class_name': 'CK3dObject'},
                {'id': 3, 'name': 'PR_Resetpoint_01', 'class_name': 'CK3dObject'},
                {'id': 4, 'name': 'A01_Floor_01', 'class_name': 'CK3dObject'},
                {'id': 5, 'name': 'Quader01', 'class_name': 'CK3dObject'},
                {'id': 6, 'name': 'SkyLayer', 'class_name': 'CK3dObject'},
                {'id': 7, 'name': 'P_Modul_17_01', 'class_name': 'CK3dObject'},
                {'id': 8, 'name': 'PC_TwoFlames_01', 'class_name': 'CK3dObject'},
                {'id': 9, 'name': 'PR_Resetpoint_02', 'class_name': 'CK3dObject'},
                {'id': 20, 'name': 'Tex', 'class_name': 'CKTexture'},
                {'id': 30, 'name': 'A01_Floor_01_Mesh', 'class_name': 'CKMesh'},
            ],
            'groups': {
                'PS_Levelstart': [{'id': 1, 'name': 'PS_FourFlames_01'}],
                'PE_Levelende': [{'id': 2, 'name': 'PE_Balloon_01'}],
                'PR_Resetpoints': [
                    {'id': 3, 'name': 'PR_Resetpoint_01'},
                    {'id': 9, 'name': 'PR_Resetpoint_02'},
                ],
                'PC_Checkpoints': [{'id': 8, 'name': 'PC_TwoFlames_01'}],
                'Phys_Floors': [{'id': 4, 'name': 'A01_Floor_01'}],
                'DepthTestCubes': [{'id': 5, 'name': 'Quader01'}],
                'Sector_01': [{'id': 7, 'name': 'P_Modul_17_01'}],
                'P_Modul_17_Edit_0123456789abcdef': [{'id': 7, 'name': 'P_Modul_17_01'}],
            },
            'entities': [
                {
                    'id': 1,
                    'name': 'PS_FourFlames_01',
                    'fields': [
                        {'name': 'visibility_flags', 'value': 'CK_OBJECT_INTERFACEOBJ'},
                        {'name': 'moveable_flags', 'value': 'VX_MOVEABLE_VISIBLE'},
                        {'name': 'world_matrix', 'value': identity},
                        {'name': 'current_mesh', 'value': 30},
                    ],
                },
                {
                    'id': 2,
                    'name': 'PE_Balloon_01',
                    'fields': [
                        {'name': 'visibility_flags', 'value': 'CK_OBJECT_INTERFACEOBJ'},
                        {'name': 'moveable_flags', 'value': 'VX_MOVEABLE_VISIBLE'},
                        {'name': 'world_matrix', 'value': moved},
                        {'name': 'current_mesh', 'value': 30},
                    ],
                },
                {
                    'id': 3,
                    'name': 'PR_Resetpoint_01',
                    'fields': [
                        {'name': 'visibility_flags', 'value': 'CK_OBJECT_INTERFACEOBJ'},
                        {'name': 'moveable_flags', 'value': 'VX_MOVEABLE_VISIBLE'},
                        {'name': 'world_matrix', 'value': start_reset},
                        {'name': 'current_mesh', 'value': 30},
                    ],
                },
                {
                    'id': 4,
                    'name': 'A01_Floor_01',
                    'fields': [
                        {'name': 'visibility_flags', 'value': 'CK_OBJECT_INTERFACEOBJ'},
                        {'name': 'moveable_flags', 'value': 'VX_MOVEABLE_VISIBLE'},
                        {'name': 'world_matrix', 'value': identity},
                        {'name': 'current_mesh', 'value': 30},
                    ],
                },
                {
                    'id': 5,
                    'name': 'Quader01',
                    'fields': [
                        {'name': 'visibility_flags', 'value': '0'},
                        {'name': 'moveable_flags', 'value': '0'},
                        {'name': 'world_matrix', 'value': identity},
                        {'name': 'current_mesh', 'value': 30},
                    ],
                },
                {
                    'id': 6,
                    'name': 'SkyLayer',
                    'fields': [
                        {'name': 'visibility_flags', 'value': '0'},
                        {'name': 'moveable_flags', 'value': '0'},
                        {'name': 'world_matrix', 'value': identity},
                        {'name': 'current_mesh', 'value': 30},
                    ],
                },
                {
                    'id': 7,
                    'name': 'P_Modul_17_01',
                    'fields': [
                        {'name': 'visibility_flags', 'value': 'CK_OBJECT_INTERFACEOBJ'},
                        {'name': 'moveable_flags', 'value': 'VX_MOVEABLE_VISIBLE'},
                        {'name': 'world_matrix', 'value': moved},
                        {'name': 'current_mesh', 'value': 30},
                    ],
                },
                {
                    'id': 8,
                    'name': 'PC_TwoFlames_01',
                    'fields': [
                        {'name': 'visibility_flags', 'value': 'CK_OBJECT_INTERFACEOBJ'},
                        {'name': 'moveable_flags', 'value': 'VX_MOVEABLE_VISIBLE'},
                        {'name': 'world_matrix', 'value': moved},
                        {'name': 'current_mesh', 'value': 30},
                    ],
                },
                {
                    'id': 9,
                    'name': 'PR_Resetpoint_02',
                    'fields': [
                        {'name': 'visibility_flags', 'value': 'CK_OBJECT_INTERFACEOBJ'},
                        {'name': 'moveable_flags', 'value': 'VX_MOVEABLE_VISIBLE'},
                        {'name': 'world_matrix', 'value': cp_reset},
                        {'name': 'current_mesh', 'value': 30},
                    ],
                },
            ],
            'textures': [
                {
                    'id': 20,
                    'name': 'Tex',
                    'fields': [
                        {'name': 'has_desired_video_format', 'value': 1},
                        {'name': 'has_transparent_color', 'value': 1},
                    ],
                }
            ],
            'mesh_list': [{'id': 30, 'name': 'A01_Floor_01_Mesh', 'vertices': 100}],
            'meshes': [
                {
                    'id': 30,
                    'name': 'A01_Floor_01_Mesh',
                    'fields': [
                        {'name': 'flags', 'value': 'VXMESH_VISIBLE'},
                        {
                            'name': 'vertices',
                            'items': [
                                {
                                    'fields': [
                                        {'name': 'position', 'value': '(0, 0, 0)'},
                                        {'name': 'normal', 'value': '(0, 1, 0)'},
                                    ]
                                },
                                {
                                    'fields': [
                                        {'name': 'position', 'value': '(1, 0, 0)'},
                                        {'name': 'normal', 'value': '(0, 1, 0)'},
                                    ]
                                },
                                {
                                    'fields': [
                                        {'name': 'position', 'value': '(0, 0, 1)'},
                                        {'name': 'normal', 'value': '(0, 1, 0)'},
                                    ]
                                },
                            ],
                        },
                        {'name': 'face_vertex_indices', 'items': [0, 1, 2]},
                    ],
                }
            ],
        }
        state.update(overrides)

        class FakeNmo:
            def data(self, *args):
                if args[:2] == ('convert', 'version'):
                    return {'file_version': state['file_version']}
                if args[:2] == ('object', 'list'):
                    return {'objects': state['objects']}
                if args[:2] == ('group', 'list'):
                    return {
                        'groups': [
                            {'id': i + 1, 'name': name}
                            for i, name in enumerate(state['groups'].keys())
                        ]
                    }
                if args[:2] == ('group', 'show'):
                    idx = int(args[3]) - 1
                    name = list(state['groups'].keys())[idx]
                    return {'members': state['groups'][name]}
                if args[:3] == ('object', 'export', '--class'):
                    cls = args[3]
                    if cls == 'CK3dObject':
                        return {'objects': state['entities']}
                    if cls == 'CKTexture':
                        return {'objects': state['textures']}
                    if cls == 'CKMesh':
                        return {'objects': state['meshes']}
                if args[:2] == ('mesh', 'list'):
                    return {'meshes': state['mesh_list']}
                raise AssertionError(f'unexpected call: {args}')

        return FakeNmo(), state

    def test_clean_level_with_runtime_variant_passes_without_warnings(self):
        nmo, _ = self._mock_nmo()
        report = level_check.check(Path('Level_01.NMO'), nmo)
        self.assertEqual(report.count('error'), 0, report.items)
        self.assertEqual(report.count('warning'), 0, report.items)
        codes = {item['code'] for item in report.items}
        self.assertIn('element_runtime_variant', codes)

    def test_flags_virtools21_compat_and_geometry_defects(self):
        nmo, state = self._mock_nmo(file_version=9)
        state['objects'].append({'id': 99, 'name': 'Lvl', 'class_name': 'CKLevel'})
        state['groups']['Shadow'] = [{'name': 'A01_Floor_01'}]
        state['entities'][1]['fields'][1]['value'] = 'VX_MOVEABLE_VISIBLE|VX_MOVEABLE_WORLDALIGNED'
        state['entities'][5]['fields'][0]['value'] = 'CK_OBJECT_INTERFACEOBJ'
        state['textures'][0]['fields'][1]['value'] = 0
        state['mesh_list'][0]['vertices'] = 70000
        # Non-unit normal + welded 90-degree zero-normal edge on floor mesh.
        state['meshes'][0]['fields'][1]['items'] = [
            {'fields': [{'name': 'position', 'value': '(0, 0, 0)'}, {'name': 'normal', 'value': '(0, 0, 0)'}]},
            {'fields': [{'name': 'position', 'value': '(1, 0, 0)'}, {'name': 'normal', 'value': '(0, 0, 0)'}]},
            {'fields': [{'name': 'position', 'value': '(0, 0, 1)'}, {'name': 'normal', 'value': '(0, 0.5, 0)'}]},
            {'fields': [{'name': 'position', 'value': '(0, -1, 0)'}, {'name': 'normal', 'value': '(0, 0, 0)'}]},
        ]
        state['meshes'][0]['fields'][2]['items'] = [0, 1, 2, 0, 3, 1]

        report = level_check.check(Path('Bad.NMO'), nmo)
        by_code = {item['code']: item['severity'] for item in report.items}
        self.assertEqual(by_code.get('unsupported_file_version'), 'error')
        self.assertEqual(by_code.get('level_wrapper_classes'), 'warning')
        self.assertEqual(by_code.get('worldaligned_transformed'), 'error')
        self.assertEqual(by_code.get('texture_missing_transparent_color'), 'error')
        self.assertEqual(by_code.get('visible_sky_layer'), 'warning')
        self.assertEqual(by_code.get('mesh_vertex_limit'), 'error')
        self.assertEqual(by_code.get('mesh_non_unit_normals'), 'warning')
        self.assertEqual(by_code.get('mesh_welded_hard_edges'), 'warning')
        self.assertEqual(by_code.get('shared_shadow_mesh'), 'warning')

    def test_flags_no_checkpoints_missing_sector_01_shadow_overlaps_and_scientific_normals(self):
        nmo, state = self._mock_nmo()
        state['groups']['PR_Resetpoints'] = [{'id': 3, 'name': 'PR_Resetpoint_01'}]
        state['groups']['PC_Checkpoints'] = []
        del state['groups']['Sector_01']
        state['groups']['Shadow'] = [{'id': 4, 'name': 'A01_Floor_01'}]
        state['textures'][0]['fields'].append({'name': 'uses_texonly_identifier', 'value': 1})
        # Two stacked upward triangles in A01_Floor_01 (dy=10) + huge scientific-notation normal 1e+06.
        state['meshes'][0]['fields'][1]['items'] = [
            {'fields': [{'name': 'position', 'value': '(0, 0, 0)'}, {'name': 'normal', 'value': '(0, 1, 0)'}]},
            {'fields': [{'name': 'position', 'value': '(0, 0, 4)'}, {'name': 'normal', 'value': '(0, 1, 0)'}]},
            {'fields': [{'name': 'position', 'value': '(4, 0, 0)'}, {'name': 'normal', 'value': '(0, 0, 1e+06)'}]},
            {'fields': [{'name': 'position', 'value': '(0, 10, 0)'}, {'name': 'normal', 'value': '(0, 1, 0)'}]},
            {'fields': [{'name': 'position', 'value': '(0, 10, 4)'}, {'name': 'normal', 'value': '(0, 1, 0)'}]},
            {'fields': [{'name': 'position', 'value': '(4, 10, 0)'}, {'name': 'normal', 'value': '(0, 1, 0)'}]},
        ]
        state['meshes'][0]['fields'][2]['items'] = [0, 1, 2, 3, 4, 5]
        report = level_check.check(Path('Stacked.NMO'), nmo)
        by_code = {item['code']: item['severity'] for item in report.items}
        self.assertEqual(by_code.get('no_checkpoints'), 'warning')
        self.assertEqual(by_code.get('missing_sector_01'), 'error')
        self.assertEqual(by_code.get('texture_uses_texonly'), 'error')
        self.assertEqual(by_code.get('mesh_non_unit_normals'), 'warning')
        self.assertEqual(by_code.get('shadow_vertical_overlap'), 'warning')


class BatchRemediationRegressionTests(unittest.TestCase):
    def test_matrix_of_parses_positive_and_uppercase_exponents(self):
        raw = (
            '[[1E+00, 0, 0, 1.5e+02], '
            '[0, 1.0e+00, 0, -2.5E-02], '
            '[0, 0, 1, 3.0E+01], '
            '[0, 0, 0, 1]]'
        )
        m = matrix_of(raw)
        self.assertEqual(len(m), 16)
        self.assertAlmostEqual(m[3], 150.0)
        self.assertAlmostEqual(m[7], -0.025)
        self.assertAlmostEqual(m[11], 30.0)

    def test_mesh_split_preserves_triangles_and_caps_vertices(self):
        mesh = Mesh()
        for k in range(20):
            x = float(k * 5)
            mesh.quad(
                'Floor_Top_Flat',
                (0.0, 1.0, 0.0),
                ((x, 0.0, 0.0), (0.0, 0.0)),
                ((x + 4.0, 0.0, 0.0), (1.0, 0.0)),
                ((x + 4.0, 0.0, 4.0), (1.0, 1.0)),
                ((x, 0.0, 4.0), (0.0, 1.0)),
            )
        chunks = mesh.split(max_vertices=12)
        self.assertGreater(len(chunks), 3)
        self.assertEqual(sum(c.face_count for c in chunks), mesh.face_count)
        for chunk in chunks:
            self.assertLessEqual(len(chunk.corners), 12)

    def test_default_fall_zones_cover_long_rail_interior(self):
        with tempfile.TemporaryDirectory() as tmp:
            out = Path(tmp)
            rail = Mesh()
            # A single 120-unit straight quad at y=-30 (only vertices at x=0 and x=120).
            rail.quad(
                'Rail_Environment',
                (0.0, 1.0, 0.0),
                ((0.0, -30.0, -1.0), (0.0, 0.0)),
                ((120.0, -30.0, -1.0), (1.0, 0.0)),
                ((120.0, -30.0, 1.0), (1.0, 1.0)),
                ((0.0, -30.0, 1.0), (0.0, 1.0)),
            )
            rail.write(out / 'rail.obj')
            # High platform above the middle of the rail (x=50..70, y=0).
            write_box(out / 'deck.obj', (50.0, 70.0, -5.0, 0.0, -10.0, 10.0))
            objects = [
                {
                    'name': 'A01_Rail_01',
                    'mesh': {'obj': 'rail.obj'},
                    'transform': {'position': [0.0, 0.0, 0.0]},
                    'groups': ['Phys_FloorRails'],
                },
                {
                    'name': 'A01_Floor_01',
                    'mesh': {'obj': 'deck.obj'},
                    'transform': {'position': [0.0, 0.0, 0.0]},
                    'groups': ['Phys_Floors'],
                },
            ]
            falls.write_fall_zones(objects, out)
            audit = json.loads((out / 'death_zones.json').read_text(encoding='utf-8'))
            # No death box overlapping (x=60, z=0) may have top above -30 (rail height).
            for box in audit['boxes']:
                if box[0] <= 60.0 <= box[1] and box[4] <= 0.0 <= box[5]:
                    self.assertLess(box[3], -30.0)

    def test_fall_into_area_with_fan_and_on_grid_rail_elevation_return(self):
        route = {
            'start': {'heading': '+x'},
            'sectors': [
                [
                    {'road': 10},
                    {'rail': 10},
                    {'fall': 10, 'forward': 10},
                    {
                        'area': [15, 15],
                        'elements': [{'kind': 'P_Modul_18', 'at': [7.5, 0]}],
                    },
                    {'rail': 15, 'rise': 10},
                    {'road': 10},
                ],
                [{'road': 10}],
            ],
        }
        lay = route_layout.Layout(route)
        # Ensure P_Modul_18 punched a 2x2 hole in the area's own grid (not stale pre-fall grid).
        hole_grids = [g for s in lay.sectors for g in s.floors if g.holes]
        self.assertEqual(len(hole_grids), 1)
        self.assertEqual(len(hole_grids[0].holes), 4)

    def test_split_sector_floors_isolates_multi_piece_grid_and_aabb_bleed(self):
        # Single grid with two pieces plus a separate upper grid overlapping the lower one.
        g_low = Floors((0.0, 0.0))
        g_low.area(0.0, 0.0, 10.0, 10.0, 0.0)
        g_low.area(10.0, 0.0, 20.0, 10.0, 0.0)
        g_high = Floors((0.0, 0.0))
        g_high.area(0.0, 0.0, 10.0, 10.0, 12.0)
        sec = route_layout.Sector(1)
        sec.floors = [g_low, g_high]
        chunks = build.split_sector_floors(sec)
        # g_high must not merge with g_low's overlapping piece (and g_low's y=0 pieces stay safe).
        self.assertGreaterEqual(len(chunks), 2)
        for chunk in chunks:
            ys = [
                float(pl.split()[2])
                for pl, _, _ in chunk.corners
            ]
            # No chunk may span both y=0 and y=12 decks.
            self.assertLess(max(ys) - min(ys), 8.0)

    def test_incremental_chunk_key_sorts_numerically_past_99(self):
        names = ['sector1_100.obj', 'sector1_2.obj', 'sector1_10.obj', 'sector1.obj']
        ordered = sorted(names, key=lambda n: incremental._chunk_key('sector', 1, n))
        self.assertEqual(ordered, ['sector1.obj', 'sector1_2.obj', 'sector1_10.obj', 'sector1_100.obj'])

    def test_tunnel_shell_rejects_vertical_segment_cleanly(self):
        with self.assertRaisesRegex(ValueError, 'vertical'):
            sculpt.SculptMesh().tunnel_shell('Floor_Top_Flat', (0.0, 0.0, 0.0), (0.0, 10.0, 0.0), 3.0, 2.0, 2.0)

    def test_props_rejects_nan_and_counts_raw_obj_corners(self):
        with tempfile.TemporaryDirectory() as tmp:
            bad = Path(tmp) / 'nan.obj'
            bad.write_text(
                'usemtl Floor_Top_Flat\nv nan 0 0\nv 1 0 0\nv 0 0 1\nvn 0 1 0\nf 1//1 2//1 3//1\n',
                encoding='utf-8',
            )
            with self.assertRaisesRegex(ValueError, 'finite'):
                route_props._validate_obj(bad, {'Floor_Top_Flat'}, 'nan_prop')
            obj = Path(tmp) / 'cube.obj'
            # 3 positions, 2 normals -> 4 unique (v, vt, vn) index tuples across 2 triangles.
            obj.write_text(
                '\n'.join(
                    [
                        'v 0 0 0',
                        'v 1 0 0',
                        'v 0 1 0',
                        'vn 0 0 1',
                        'vn 0 0 -1',
                        'f 1//1 2//1 3//1',
                        'f 1//2 2//1 3//1',
                    ]
                )
                + '\n',
                encoding='utf-8',
            )
            self.assertEqual(route_props._raw_obj_vertex_count(obj), 4)

    def test_overhanging_catalog_shells_exclude_shadow_group(self):
        for res_name, part_name in (('FanTower', 'Floor_FanTower'), ('Twist', 'Modul11')):
            parts = resource(res_name)['parts']
            part = next(p for p in parts if p['name'] == part_name)
            self.assertNotIn('Shadow', part['groups'])


if __name__ == '__main__':
    unittest.main()
