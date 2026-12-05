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

from ballance.core.nmo import Nmo, compose_matrix, matrix_of, place
from ballance.core.obj import Mesh, read_obj, write_box
from ballance.core import project as core_project
from ballance.extract import release
from ballance.route import shadow_split
from ballance.core import obj as core_obj
from ballance.extract import check as level_check
from ballance.game.resources import resource
from ballance.kit import railings, sculpt
from ballance.kit.floors import Floors
from ballance.kit.rails import Beam, Rails, Ring
from ballance.route import (
    assets as route_assets,
    attachments as route_attachments,
    build,
    falls,
    incremental,
    layout as route_layout,
    manifest as route_manifest,
    props as route_props,
    scenery as route_scenery,
)
from ballance.runtime import harness as verify_harness
from ballance.extract import scene as view_scene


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
            # Consumers (extract.scene.load_project and falls) resolve mesh.of cleanly.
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

    def test_cross_sector_single_slope_subdivides_and_clears_external_receiver(self):
        # Single long sloping road rising from y=-5 to y=+5 (underside -10..0)
        # passing over an external lower deck at x=15..25, y=-12 (top -12, ball top -8).
        g = Floors((0.0, 0.0))
        g.road(0.0, 0.0, 30.0, 5.0, -5.0, 5.0)
        sec = route_layout.Sector(1)
        sec.floors = [g]
        ext_lower = [(15.0, 25.0, -17.0, -12.0, -2.5, 7.5)]
        chunks = build.split_sector_floors(sec, external_receivers=ext_lower)
        self.assertGreaterEqual(len(chunks), 2)
        # Every chunk overlapping ext_lower in XZ must keep fmin.y > -12 + 4.0 (-8.0).
        for ch in chunks:
            bb = core_obj.mesh_bbox(ch)
            assert bb is not None
            if min(bb[1], 25.0) - max(bb[0], 15.0) > 0.1 and min(bb[5], 7.5) - max(bb[4], -2.5) > 0.1:
                self.assertGreater(bb[2], -8.0, f'chunk {bb} dips into lower deck ball band')

    def test_shadow_checker_uses_exact_xz_triangle_intersection(self):
        nmo, state = CheckLevelGateTests._mock_nmo(self)
        state['groups']['Shadow'] = [{'id': 4, 'name': 'A01_Floor_01'}]
        # 1) Huge lower triangle (0..100) + small upper triangle inside it at y=10
        # whose centroids land in completely different cells -> MUST flag overlap!
        state['meshes'][0]['fields'][1]['items'] = [
            {'fields': [{'name': 'position', 'value': '(0, 0, 0)'}, {'name': 'normal', 'value': '(0, 1, 0)'}]},
            {'fields': [{'name': 'position', 'value': '(0, 0, 100)'}, {'name': 'normal', 'value': '(0, 1, 0)'}]},
            {'fields': [{'name': 'position', 'value': '(100, 0, 0)'}, {'name': 'normal', 'value': '(0, 1, 0)'}]},
            {'fields': [{'name': 'position', 'value': '(5, 10, 5)'}, {'name': 'normal', 'value': '(0, 1, 0)'}]},
            {'fields': [{'name': 'position', 'value': '(5, 10, 8)'}, {'name': 'normal', 'value': '(0, 1, 0)'}]},
            {'fields': [{'name': 'position', 'value': '(8, 10, 5)'}, {'name': 'normal', 'value': '(0, 1, 0)'}]},
        ]
        state['meshes'][0]['fields'][2]['items'] = [0, 1, 2, 3, 4, 5]
        rep1 = level_check.check(Path('DiffTriangulation.NMO'), nmo)
        ov = [it for it in rep1.items if it['code'] == 'shadow_vertical_overlap']
        self.assertEqual(len(ov), 1)
        self.assertEqual(ov[0].get('objects'), ['A01_Floor_01'])

        # 2) Two disjoint small triangles in the SAME 2x2 cell separated by dy=4 -> MUST NOT flag!
        state['meshes'][0]['fields'][1]['items'] = [
            {'fields': [{'name': 'position', 'value': '(0.0, 0, 0.0)'}, {'name': 'normal', 'value': '(0, 1, 0)'}]},
            {'fields': [{'name': 'position', 'value': '(0.0, 0, 0.5)'}, {'name': 'normal', 'value': '(0, 1, 0)'}]},
            {'fields': [{'name': 'position', 'value': '(0.5, 0, 0.0)'}, {'name': 'normal', 'value': '(0, 1, 0)'}]},
            {'fields': [{'name': 'position', 'value': '(1.0, 4, 1.0)'}, {'name': 'normal', 'value': '(0, 1, 0)'}]},
            {'fields': [{'name': 'position', 'value': '(1.0, 4, 1.5)'}, {'name': 'normal', 'value': '(0, 1, 0)'}]},
            {'fields': [{'name': 'position', 'value': '(1.5, 4, 1.0)'}, {'name': 'normal', 'value': '(0, 1, 0)'}]},
        ]
        rep2 = level_check.check(Path('SameCellDisjoint.NMO'), nmo)
        self.assertNotIn('shadow_vertical_overlap', {it['code'] for it in rep2.items})

    def test_compose_matrix_and_load_project_match_c_authoring(self):
        # Verify Euler [0, 90, 90] with non-uniform scale matches scene_authoring.c:
        # local +X maps to -Z scaled by sx.
        m = compose_matrix([10.0, 20.0, 30.0], [0.0, 90.0, 90.0], [2.0, 3.0, 4.0])
        p = place(m, (1.0, 0.0, 0.0))
        self.assertAlmostEqual(p[0], 10.0, places=5)
        self.assertAlmostEqual(p[1], 20.0, places=5)
        self.assertAlmostEqual(p[2], 28.0, places=5)
        if os.environ.get('NMO_TEST_CLI'):
            with tempfile.TemporaryDirectory() as tmp:
                folder = Path(tmp)
                write_box(folder / 'b.obj', (0.0, 1.0, 0.0, 1.0, 0.0, 1.0))
                manifest = {
                    'version': 1,
                    'document': {'name': 'XformTest', 'kind': 'objects'},
                    'scenes': [
                        {
                            'name': 'XformTest',
                            'objects': [
                                {
                                    'name': 'Obj_01',
                                    'class': 'CK3dObject',
                                    'mesh': {'obj': 'b.obj'},
                                    'transform': {
                                        'position': [10.0, 20.0, 30.0],
                                        'rotation_euler_deg': [30.0, 90.0, 45.0],
                                        'scale': [2.0, 3.0, 4.0],
                                    },
                                    'groups': [],
                                }
                            ],
                        }
                    ],
                }
                (folder / 'manifest.json').write_text(json.dumps(manifest), encoding='utf-8')
                nmo = Nmo(os.environ['NMO_TEST_CLI'])
                out_nmo = folder / 'out.nmo'
                nmo.run('patch', 'apply', '--project', str(folder / 'manifest.json'), '-o', str(out_nmo))
                objs = nmo.objects(out_nmo, 'CK3dObject')
                c_mat = matrix_of(
                    next(f['value'] for f in objs[0]['fields'] if f['name'] == 'world_matrix')
                )
                py_mat = compose_matrix([10.0, 20.0, 30.0], [30.0, 90.0, 45.0], [2.0, 3.0, 4.0])
                for a, b in zip(c_mat, py_mat):
                    self.assertAlmostEqual(a, b, places=4)

    def test_pack_release_block_codes_preserves_existing_output(self):
        if not os.environ.get('NMO_TEST_CLI'):
            self.skipTest('NMO_TEST_CLI not set')
        route = {'start': {'heading': '+x'}, 'sectors': [[{'road': 10}]]}
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            proj = root / 'proj'
            self.assertEqual(build.build(route, proj, None, 'Preserve'), 0)
            target = root / 'release.nmo'
            sentinel = b'ORIGINAL-GOOD-RELEASE-BYTES'
            target.write_bytes(sentinel)
            nmo = Nmo(os.environ['NMO_TEST_CLI'])
            with self.assertRaisesRegex(ValueError, 'blocked'):
                release.pack_release(
                    proj, target, nmo, compress=0, check=True, strict=False, block_codes=('no_checkpoints',)
                )
            self.assertEqual(target.read_bytes(), sentinel)

    def test_scenery_on_floor_ignores_distant_lower_deck_and_rejects_mid_slab_pillar(self):
        lay = route_layout.Layout({'start': {'heading': '+x'}, 'sectors': [[{'area': [20, 20]}]]})
        area_part = next(p for p in lay.parts if p.what == 'area')
        tris = route_attachments.part_surface_triangles(area_part)
        xs = [p[0] for t in tris for p in t.points]
        zs = [p[2] for t in tris for p in t.points]
        cx, cz = (min(xs) + max(xs)) / 2.0, (min(zs) + max(zs)) / 2.0
        # Lower floor at y=0 does not block a Tower sitting 100 units above it.
        self.assertFalse(route_scenery.on_floor(lay, cx, cz, 3.2, y=100.0))
        self.assertTrue(route_scenery.on_floor(lay, cx, cz, 3.2, y=0.0))
        # Pillar capital floating inside a flat floor slab (top=-2 between -5 and 0) fails contact.
        regions = [(min(xs), max(xs), -5.0, 0.7, min(zs), max(zs))]
        self.assertFalse(
            route_attachments.supported(
                (cx - 2.0, cx + 2.0, -330.0, -2.0, cz - 2.0, cz + 2.0), regions, tris
            )
        )
        self.assertTrue(
            route_attachments.supported(
                (cx - 2.0, cx + 2.0, -330.0, -5.0, cz - 2.0, cz + 2.0), regions, tris
            )
        )

    def test_props_negative_indices_uv_nan_and_eager_def_schema(self):
        with tempfile.TemporaryDirectory() as tmp:
            p = Path(tmp)
            obj = p / 'neg.obj'
            obj.write_text('v 0 0 0\nv 1 0 0\nv 0 0 1\nf 1 2 3\nf -3 -2 -1\n', encoding='utf-8')
            self.assertEqual(route_props._raw_obj_vertex_count(obj), 3)
            bad_uv = p / 'bad_uv.obj'
            bad_uv.write_text(
                'usemtl Floor_Top_Flat\nv 0 0 0\nv 1 0 0\nv 0 0 1\nvt nan 0\nvn 0 1 0\n'
                'f 1/1/1 2/1/1 3/1/1\n',
                encoding='utf-8',
            )
            with self.assertRaisesRegex(ValueError, 'texture coordinate'):
                route_props._validate_obj(bad_uv, {'Floor_Top_Flat'}, 'bad_uv')
            with self.assertRaisesRegex(ValueError, 'uv_scale'):
                route_props._validate_uv_scale(True, 'bool_scale')
            with self.assertRaisesRegex(ValueError, 'uv_scale'):
                route_props._validate_uv_scale(float('nan'), 'nan_scale')
            # Unused prop_def with mutually exclusive obj + parts fails eagerly.
            lay = route_layout.Layout({'start': {'heading': '+x'}, 'sectors': [[{'road': 10}]]})
            with self.assertRaisesRegex(ValueError, 'exactly one'):
                route_props.prepare(
                    {'prop_defs': {'bad': {'obj': 'a.obj', 'parts': [{'box': [1, 1, 1]}]}}},
                    lay,
                    p,
                    [],
                )

    def test_railings_reject_180_reversal_and_falls_empty_and_matrix_strictness(self):
        with self.assertRaisesRegex(ValueError, '180'):
            railings.centre_line([(0.0, 0.0, 0.0), (10.0, 0.0, 0.0), (0.0, 0.0, 0.0)])
        with self.assertRaisesRegex(ValueError, 'no physical floor'):
            falls.fall_boxes([])
        self.assertEqual(matrix_of('1 0 0 0 0 1 0 0 0 0 1 0 0 0 0'), [])
        self.assertEqual(matrix_of('1 0 0 0 0 nan 0 0 0 0 1 0 0 0 0 1'), [])

    def test_harness_fingerprint_tracks_effective_nmo_data_dir(self):
        nmo = Nmo('nmo')
        with tempfile.TemporaryDirectory() as d1, tempfile.TemporaryDirectory() as d2:
            (Path(d1) / 'virtools_operation_types.json').write_text('{"a": 1}', encoding='utf-8')
            (Path(d2) / 'virtools_operation_types.json').write_text('{"a": 2}', encoding='utf-8')
            old = os.environ.get('NMO_DATA_DIR')
            try:
                os.environ['NMO_DATA_DIR'] = d1
                fp1 = verify_harness._cache_fingerprint(nmo)
                os.environ['NMO_DATA_DIR'] = d2
                fp2 = verify_harness._cache_fingerprint(nmo)
                self.assertNotEqual(fp1, fp2)
            finally:
                if old is None:
                    os.environ.pop('NMO_DATA_DIR', None)
                else:
                    os.environ['NMO_DATA_DIR'] = old

    def test_check_flags_malformed_shadow_matrix_vertex_and_idless_entities(self):
        nmo, state = CheckLevelGateTests._mock_nmo(self)
        # Strip IDs from all entities & groups to verify ID-less mock entities still run checks.
        for ent in state['entities']:
            ent.pop('id', None)
        for members in state['groups'].values():
            for m in members:
                m.pop('id', None)
        state['entities'][1]['fields'][1]['value'] = 'VX_MOVEABLE_VISIBLE|VX_MOVEABLE_WORLDALIGNED'
        state['entities'][3]['fields'][2]['value'] = '(1,0,0,0; 0,nan,0,0; 0,0,1,0; 0,0,0,1)'
        state['groups']['Shadow'] = [{'name': 'A01_Floor_01'}]
        rep = level_check.check(Path('BadMat.NMO'), nmo)
        codes = {it['code'] for it in rep.items}
        self.assertIn('worldaligned_transformed', codes)
        self.assertIn('invalid_entity_matrix', codes)

    def test_area_blocks_emit_outside_shadow_without_fragmenting_floor(self):
        route = {
            'start': {'heading': '+x'},
            'sectors': [
                [
                    {'road': 10},
                    {
                        'area': [20, 20],
                        'blocks': [[5, 5, 15], [5, -5, 10], [15, 5, 5]],
                    },
                    {'road': 10},
                ]
            ],
        }
        with tempfile.TemporaryDirectory() as tmp:
            out = Path(tmp) / 'proj'
            rc = build.build(route, out, None, 'BlocksTest')
            self.assertEqual(rc, 0)
            self.assertTrue((out / 'blocks1.obj').is_file())
            manifest = json.loads((out / 'manifest.json').read_text(encoding='utf-8'))
            objs = {o['name']: o for o in manifest['scenes'][0]['objects']}
            self.assertIn('A01_Block_01', objs)
            self.assertIn('Phys_Floors', objs['A01_Block_01']['groups'])
            self.assertNotIn('Shadow', objs['A01_Block_01']['groups'])
            floor_objs = [n for n in objs if n.startswith('A01_Floor_') and n != 'A01_Floor_01']
            self.assertEqual(len(floor_objs), 1)

    def test_builder_and_checker_share_exact_xz_overlap_on_large_plus_inner_triangle(self):
        # Exact shared fixture: large lower triangle (0..20) + small inner upper
        # triangle (2..4) at y=10 with different centroids.
        def _stacked_extra(mesh, _x, _z):
            mesh.triangle(
                'Floor_Top_Flat',
                (0.0, 1.0, 0.0),
                ((0.0, 0.0, 0.0), (0.0, 0.0)),
                ((0.0, 0.0, 20.0), (0.0, 1.0)),
                ((20.0, 0.0, 0.0), (1.0, 0.0)),
            )
            mesh.triangle(
                'Floor_Top_Flat',
                (0.0, 1.0, 0.0),
                ((2.0, 10.0, 2.0), (0.0, 0.0)),
                ((2.0, 10.0, 4.0), (0.0, 1.0)),
                ((4.0, 10.0, 2.0), (1.0, 0.0)),
            )

        def _mesh_to_mock(m, mid):
            faces = core_obj.extract_faces(m)
            verts = []
            idxs = []
            for _mat, _keys, pts in faces:
                base = len(verts)
                for x, y, z in pts:
                    verts.append({'fields': [{'name': 'position', 'value': f'({x}, {y}, {z})'}]})
                for k in range(1, len(pts) - 1):
                    idxs.extend([base, base + k, base + k + 1])
            return {
                'id': mid,
                'fields': [
                    {'name': 'vertices', 'items': verts},
                    {'name': 'face_vertex_indices', 'items': idxs},
                ],
            }

        # Confirm raw unsplit mesh triggers shadow_vertical_overlap in checker.
        raw = Mesh()
        _stacked_extra(raw, 0.0, 0.0)
        ident = '(1,0,0,0; 0,1,0,0; 0,0,1,0; 0,0,0,1)'
        rep_raw = level_check.Report()
        level_check._check_shadow_geometry(
            [('Raw', {'current_mesh': 1, 'world_matrix': ident})],
            {1: _mesh_to_mock(raw, 1)},
            rep_raw,
        )
        self.assertIn('shadow_vertical_overlap', {it['code'] for it in rep_raw.items})

        # Feed the exact same fixture into split_sector_floors(): must split cleanly
        # so the checker reports zero shadow_vertical_overlap on the resulting chunks.
        sec = route_layout.Sector()
        sec.extras.append((_stacked_extra, (0.0, 0.0)))
        chunks = build.split_sector_floors(sec)
        self.assertGreaterEqual(len(chunks), 2)
        for ch in chunks:
            self.assertFalse(shadow_split.mesh_has_vertical_overlap(ch))
        ents = [(f'Chunk_{i}', {'current_mesh': i + 1, 'world_matrix': ident}) for i in range(len(chunks))]
        meshes = {i + 1: _mesh_to_mock(ch, i + 1) for i, ch in enumerate(chunks)}
        rep_split = level_check.Report()
        level_check._check_shadow_geometry(ents, meshes, rep_split)
        self.assertNotIn('shadow_vertical_overlap', {it['code'] for it in rep_split.items})

    def test_shadow_aabb_bleed_detects_interior_sloped_overlap_via_half_plane_clip(self):
        # Upper horizontal triangle at y=10 (fmin.y=10); lower same-XZ triangle
        # slopes from y=0 to y=10. No vertex satisfies both (ya - yb > 2.5) and
        # (10 <= yb + 4.0), but the interior strip yb in [6.0, 7.5) satisfies both.
        ident = '(1,0,0,0; 0,1,0,0; 0,0,1,0; 0,0,0,1)'

        def _tri_mesh(mid, pts):
            return {
                'id': mid,
                'fields': [
                    {
                        'name': 'vertices',
                        'items': [
                            {'fields': [{'name': 'position', 'value': f'({x}, {y}, {z})'}]}
                            for x, y, z in pts
                        ],
                    },
                    {'name': 'face_vertex_indices', 'items': [0, 1, 2]},
                ],
            }

        upper = _tri_mesh(1, [(0.0, 10.0, 0.0), (0.0, 10.0, 10.0), (10.0, 10.0, 0.0)])
        lower_bleed = _tri_mesh(2, [(0.0, 0.0, 0.0), (0.0, 10.0, 10.0), (10.0, 0.0, 0.0)])
        rep = level_check.Report()
        level_check._check_shadow_geometry(
            [
                ('Upper', {'current_mesh': 1, 'world_matrix': ident}),
                ('Lower', {'current_mesh': 2, 'world_matrix': ident}),
            ],
            {1: upper, 2: lower_bleed},
            rep,
        )
        bleed_items = [it for it in rep.items if it['code'] == 'shadow_aabb_bleed']
        self.assertEqual(len(bleed_items), 1)
        self.assertEqual(bleed_items[0]['pairs'], [['Upper', 'Lower']])
        details = bleed_items[0]['pair_details']
        self.assertEqual(len(details), 1)
        self.assertEqual(len(details[0]['upper_world_sha256']), 64)
        self.assertEqual(len(details[0]['lower_world_sha256']), 64)

        # Negative control: lower triangle maxes at y=5.5 (< 10 - 4.0), so zero bleed.
        lower_safe = _tri_mesh(3, [(0.0, 0.0, 0.0), (0.0, 5.5, 10.0), (10.0, 0.0, 0.0)])
        rep_safe = level_check.Report()
        level_check._check_shadow_geometry(
            [
                ('Upper', {'current_mesh': 1, 'world_matrix': ident}),
                ('LowerSafe', {'current_mesh': 3, 'world_matrix': ident}),
            ],
            {1: upper, 3: lower_safe},
            rep_safe,
        )
        self.assertNotIn('shadow_aabb_bleed', {it['code'] for it in rep_safe.items})

    def test_incremental_and_cold_build_match_across_sub_millimeter_receiver_threshold(self):
        # Construct a 2-sector route where Sector 2 crosses beneath Sector 1's
        # descending ramp (s1 ymin=-11.7) right across the shadow hazard boundary
        # (-15.7001 -> 1 chunk vs -15.6999 -> 5 chunks), where both values
        # rounded identically to -15.700 under 3-decimal quantization.
        def _make_route(s2_drop: float) -> dict:
            return {
                'start': {'heading': '+x'},
                'sectors': [
                    [
                        {'road': 20, 'drop': 6.0},
                        {'road': 10},
                    ],
                    [
                        {'road': 10},
                        {'turn': 'right'},
                        {'road': 15, 'drop': s2_drop},
                        {'turn': 'right'},
                        {'road': 30},
                        {'turn': 'right'},
                        {'road': 25},
                    ],
                ],
            }

        route_a = _make_route(9.7001)
        route_b = _make_route(9.6999)
        lay_a = route_layout.Layout(route_a)
        lay_b = route_layout.Layout(route_b)
        ext_a, ctx_a = shadow_split.level_shadow_receivers(lay_a, None)
        ext_b, ctx_b = shadow_split.level_shadow_receivers(lay_b, None)
        self.assertTrue(ctx_a[0] and ctx_b[0])
        self.assertEqual(len(build.split_sector_floors(lay_a.sectors[0], external_receivers=ext_a[0])), 1)
        self.assertGreater(len(build.split_sector_floors(lay_b.sectors[0], external_receivers=ext_b[0])), 1)
        # Lossless hex encoding ensures sub-millimeter differences invalidate Sector 1's key.
        self.assertNotEqual(
            incremental.keys(route_a, None, shadow_contexts=ctx_a)[0],
            incremental.keys(route_b, None, shadow_contexts=ctx_b)[0],
        )

        with tempfile.TemporaryDirectory() as tmp:
            p = Path(tmp)
            inc_out = p / 'inc'
            cold_out = p / 'cold'
            self.assertEqual(build.build(route_a, inc_out, None, 'SubMm'), 0)
            self.assertEqual(build.build(route_b, inc_out, None, 'SubMm', incremental=True), 0)
            self.assertEqual(build.build(route_b, cold_out, None, 'SubMm', incremental=False), 0)
            inc_objs = sorted(f.name for f in inc_out.glob('sector1*.obj'))
            cold_objs = sorted(f.name for f in cold_out.glob('sector1*.obj'))
            self.assertEqual(inc_objs, cold_objs)
            self.assertGreater(len(cold_objs), 1)
            for name in cold_objs:
                self.assertEqual(
                    core_project.digest(inc_out / name),
                    core_project.digest(cold_out / name),
                    f'incremental vs cold mismatch on {name}',
                )

    def test_intra_shadow_check_dense_planar_mesh_uses_bounded_memory(self):
        import tracemalloc

        ident = '(1,0,0,0; 0,1,0,0; 0,0,1,0; 0,0,0,1)'
        # 20x20 grid = 800 coplanar triangles packed inside one 8x8 cell ([0,4]x[0,4]),
        # plus 1 elevated triangle outside their XZ ([5,6]x[5,6], y=10) so the bucket
        # itself spans > 2.5u vertically without any overlap.
        verts = []
        idxs = []
        n = 20
        step = 4.0 / n
        for iz in range(n + 1):
            for ix in range(n + 1):
                verts.append(
                    {'fields': [{'name': 'position', 'value': f'({ix * step}, 0.0, {iz * step})'}]}
                )
        for iz in range(n):
            for ix in range(n):
                v00 = iz * (n + 1) + ix
                v10 = v00 + 1
                v01 = v00 + (n + 1)
                v11 = v01 + 1
                idxs.extend([v00, v01, v10, v10, v01, v11])
        base = len(verts)
        for pt in [(5.0, 10.0, 5.0), (5.0, 10.0, 6.0), (6.0, 10.0, 5.0)]:
            verts.append({'fields': [{'name': 'position', 'value': f'({pt[0]}, {pt[1]}, {pt[2]})'}]})
        idxs.extend([base, base + 1, base + 2])
        mesh = {
            'id': 1,
            'fields': [
                {'name': 'vertices', 'items': verts},
                {'name': 'face_vertex_indices', 'items': idxs},
            ],
        }
        tracemalloc.start()
        try:
            rep = level_check.Report()
            level_check._check_shadow_geometry(
                [('DensePlanar', {'current_mesh': 1, 'world_matrix': ident})],
                {1: mesh},
                rep,
            )
            _, peak = tracemalloc.get_traced_memory()
        finally:
            tracemalloc.stop()
        self.assertNotIn('shadow_vertical_overlap', {it['code'] for it in rep.items})
        # Previous O(N^2) pair-set approach peaked > 50 MB for 800 triangles.
        self.assertLess(peak, 4 * 1024 * 1024, f'unexpected peak memory: {peak} bytes')

    def test_long_sloped_platform_triangle_geometrically_clips_with_uvs_to_eliminate_bleed(self):
        from ballance.kit.shapes import platform_triangle

        # Reproduces Codex counterexample: single long platform_triangle rising
        # from y=0 (x=0) to y=10 (x=30), with a lower platform under the high
        # end (x in [20, 30], y=-1).
        upper_verts = [(0.0, 0.0, 0.0), (30.0, 10.0, 0.0), (30.0, 10.0, 10.0)]
        lower_verts = [(20.0, -1.0, 0.0), (30.0, -1.0, 0.0), (30.0, -1.0, 10.0)]

        s1 = route_layout.Sector()
        s1.extras.append((platform_triangle, (0.0, 0.0), upper_verts, 5.0))
        s2 = route_layout.Sector()
        s2.extras.append((platform_triangle, (0.0, 0.0), lower_verts, 5.0))

        # Measure original upward-face area & UV linear relationship on unsplit upper mesh.
        orig_probe = Mesh()
        platform_triangle(orig_probe, 0.0, 0.0, upper_verts, 5.0)
        orig_up_area = 0.0
        for _mat, _keys, pts in core_obj.extract_faces(orig_probe):
            for tri in shadow_split.face_upward_tris(pts):
                orig_up_area += _area(list(tri))

        s2_raw = shadow_split.sector_raw_fragments(s2)
        ext_for_s1 = [bb for _, _, bb, _ in s2_raw]
        s1_chunks = build.split_sector_floors(s1, external_receivers=ext_for_s1)
        s2_chunks = build.split_sector_floors(s2)
        self.assertGreaterEqual(len(s1_chunks), 2)

        # Verify total upward area preserved and all clipped UVs remain finite & linear.
        split_up_area = 0.0
        for ch in s1_chunks:
            for _mat, keys, pts in core_obj.extract_faces(ch):
                for key in keys:
                    uv_toks = key[1].split()
                    self.assertEqual(uv_toks[0], 'vt')
                    u_val, v_val = float(uv_toks[1]), float(uv_toks[2])
                    self.assertTrue(math.isfinite(u_val) and math.isfinite(v_val))
                for tri in shadow_split.face_upward_tris(pts):
                    split_up_area += _area(list(tri))
        self.assertAlmostEqual(split_up_area, orig_up_area, places=3)

        # Feed emitted chunks into extract.check and confirm ZERO shadow_aabb_bleed.
        def _mesh_to_mock(m, mid):
            faces = core_obj.extract_faces(m)
            verts = []
            idxs = []
            for _mat, _keys, pts in faces:
                base = len(verts)
                for x, y, z in pts:
                    verts.append({'fields': [{'name': 'position', 'value': f'({x}, {y}, {z})'}]})
                for k in range(1, len(pts) - 1):
                    idxs.extend([base, base + k, base + k + 1])
            return {
                'id': mid,
                'fields': [
                    {'name': 'vertices', 'items': verts},
                    {'name': 'face_vertex_indices', 'items': idxs},
                ],
            }

        ident = '(1,0,0,0; 0,1,0,0; 0,0,1,0; 0,0,0,1)'
        ents = []
        meshes = {}
        mid = 1
        for i, ch in enumerate(s1_chunks):
            ents.append((f'S1/{i}', {'current_mesh': mid, 'world_matrix': ident}))
            meshes[mid] = _mesh_to_mock(ch, mid)
            mid += 1
        for i, ch in enumerate(s2_chunks):
            ents.append((f'S2/{i}', {'current_mesh': mid, 'world_matrix': ident}))
            meshes[mid] = _mesh_to_mock(ch, mid)
            mid += 1
        rep = level_check.Report()
        level_check._check_shadow_geometry(ents, meshes, rep)
        codes = {it['code'] for it in rep.items}
        self.assertNotIn('shadow_aabb_bleed', codes, rep.items)
        self.assertNotIn('shadow_vertical_overlap', codes, rep.items)

    def test_geometry_digest_is_lossless_for_sub_1e4_vertex_perturbations(self):
        from ballance.core import shadow as shadow_geom

        pts_a = [(0.0, 0.0, 0.0), (1.0, 0.0, 0.0), (0.0, 0.0, 1.0)]
        pts_b = [(0.0, 0.00001, 0.0), (1.0, 0.0, 0.0), (0.0, 0.0, 1.0)]
        self.assertNotEqual(
            shadow_geom.geometry_digest(pts_a, [0, 1, 2]),
            shadow_geom.geometry_digest(pts_b, [0, 1, 2]),
        )


if __name__ == '__main__':
    unittest.main()
