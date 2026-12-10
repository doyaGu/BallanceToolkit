"""Tests for arbitrary-map `.nmo -> project -> .nmo` unpack and round-trip."""

from __future__ import annotations

import json
import os
import subprocess
import sys
import tempfile
import unittest
from pathlib import Path

from PIL import Image

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from ballance.core import project
from ballance.core.nmo import Nmo, compose_matrix, field_values, matrix_of
from ballance.core.obj import read_obj
from ballance.core.script_graphs import (
    AnchorIndex,
    DATA_ARRAYS_FILE,
    GUID_BOOL,
    GUID_FLOAT,
    GUID_INT,
    GUID_MESSAGE,
    GUID_OBJECTARRAY,
    GUID_STRING,
    GUID_VECTOR,
    ObjectAnchorTable,
    SCRIPT_GRAPHS_FILE,
    clean_f32,
    compile_script_graphs_plan,
)
from ballance.extract.materials import unpack_material_entry
from ballance.extract.scene import load_project
from ballance.extract.unpack import _format_transform, unpack_level
from ballance.verify.compare import compare_nmo


def _write_png(path: Path, rgba: tuple[int, int, int, int], size: tuple[int, int] = (4, 4)) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    img = Image.new('RGBA', size, rgba)
    img.putpixel((0, 0), (255 - rgba[0], rgba[1], rgba[2], rgba[3]))
    img.save(path, format='PNG')


class UnpackUnitTests(unittest.TestCase):
    def test_format_transform_identity_translation_yturn_and_general_matrix(self) -> None:
        ident = [1.0, 0.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 1.0]
        self.assertEqual(_format_transform(ident), {'position': [0.0, 0.0, 0.0]})

        trans = list(ident)
        trans[12], trans[13], trans[14] = 5.0, -2.5, 12.0
        self.assertEqual(_format_transform(trans), {'position': [5.0, -2.5, 12.0]})

        yturn = compose_matrix((3.0, 1.0, -4.0), (0.0, 90.0, 0.0), (1.0, 1.0, 1.0))
        self.assertEqual(
            _format_transform(yturn),
            {'position': [3.0, 1.0, -4.0], 'rotation_euler_deg': [0.0, 90.0, 0.0]},
        )

        skewed = [
            -1.0, 0.25, 0.0, 0.0,
            0.0, 1.5, 0.0, 0.0,
            0.0, 0.0, 2.0, 0.0,
            10.0, -3.0, 7.0, 1.0,
        ]
        self.assertEqual(_format_transform(skewed), {'matrix': skewed})

    def test_read_obj_preserves_spaces_in_material_names(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            obj_path = Path(tmp) / 'spaced.obj'
            obj_path.write_text(
                'v 0 0 0\nv 1 0 0\nv 0 0 1\n'
                'f 1 2 3\n'
                'usemtl Floor Top #1\n'
                'f 1 2 3\n'
                'usemtl\n'
                'f 1 2 3\n',
                encoding='utf-8',
            )
            tris = read_obj(obj_path)
            self.assertEqual([t.material for t in tris], [None, 'Floor Top #1', None])

    def test_project_inputs_and_object_position_support_matrix_and_dict_slots(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            folder = Path(tmp)
            manifest = {
                'version': 1,
                'document': {'name': 'Demo', 'kind': 'objects'},
                'materials': [
                    {
                        'name': 'Multi',
                        'texture': 'textures/base.png',
                        'texture_name': 'BaseTex',
                        'textures': [{'slot': 1, 'path': 'textures/detail.png', 'name': 'DetailTex'}],
                    },
                    {
                        'name': 'Ext',
                        'texture': 'Floor_Side.bmp',
                        'texture_save': 'external',
                    },
                ],
                'scenes': [
                    {
                        'name': 'Demo',
                        'objects': [
                            {
                                'id': 'o1',
                                'name': 'A',
                                'class': 'CK3dObject',
                                'mesh': {'obj': 'meshes/a.obj'},
                                'transform': {
                                    'matrix': [
                                        1, 0, 0, 0,
                                        0, 1, 0, 0,
                                        0, 0, 1, 0,
                                        7.5, -1.0, 2.25, 1,
                                    ]
                                },
                            },
                            {
                                'id': 'o2',
                                'name': 'A',
                                'class': 'CK3dObject',
                                'mesh': {'of': 'o1'},
                            },
                        ],
                    }
                ],
            }
            (folder / 'manifest.json').write_text(json.dumps(manifest), encoding='utf-8')
            self.assertEqual(
                project.inputs(folder),
                ['manifest.json', 'meshes/a.obj', 'textures/base.png', 'textures/detail.png'],
            )
            objs = manifest['scenes'][0]['objects']
            owners = project.mesh_owners(objs)
            self.assertEqual(project.object_mesh(objs[1], owners), 'meshes/a.obj')
            self.assertEqual(project.object_position(objs[0]), [7.5, -1.0, 2.25])
            self.assertEqual(project.object_position(objs[1]), [0.0, 0.0, 0.0])

    def test_load_project_supports_transform_matrix_id_mesh_of_and_root_groups(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            folder = Path(tmp)
            (folder / 'meshes').mkdir()
            (folder / 'meshes' / 'tri.obj').write_text(
                'v 0 0 0\nv 1 0 0\nv 0 0 1\nvt 0 0\nvt 1 0\nvt 0 1\nvn 0 1 0\n'
                'f 1/1/1 2/2/1 3/3/1\n',
                encoding='utf-8',
            )
            manifest = {
                'version': 1,
                'document': {'name': 'Demo', 'kind': 'objects'},
                'groups': [{'name': 'Phys_Floors', 'objects': ['obj_1', 'obj_2']}],
                'scenes': [
                    {
                        'name': 'Demo',
                        'objects': [
                            {
                                'id': 'obj_1',
                                'name': 'Tile',
                                'class': 'CK3dObject',
                                'mesh': {'obj': 'meshes/tri.obj'},
                                'transform': {
                                    'matrix': [
                                        2.0, 0.0, 0.0, 0.0,
                                        0.0, 1.0, 0.0, 0.0,
                                        0.0, 0.0, 1.0, 0.0,
                                        10.0, 2.0, -5.0, 1.0,
                                    ]
                                },
                            },
                            {
                                'id': 'obj_2',
                                'name': 'Tile',
                                'class': 'CK3dObject',
                                'mesh': {'of': 'obj_1'},
                                'transform': {'position': [0.0, 0.0, 0.0]},
                            },
                        ],
                    }
                ],
            }
            (folder / 'manifest.json').write_text(json.dumps(manifest), encoding='utf-8')
            loaded = load_project(folder)
            self.assertEqual(len(loaded), 2)
            self.assertEqual(loaded[0].at, (10.0, 2.0, -5.0))
            self.assertEqual(loaded[0].groups, ['Phys_Floors'])
            self.assertEqual(loaded[1].groups, ['Phys_Floors'])
            self.assertEqual(loaded[0].triangles[0].points[1], (12.0, 2.0, -5.0))

    def test_unpack_material_entry_preserves_render_flags_slots_and_texture_names(self) -> None:
        def _rgba(r: float, g: float, b: float, a: float) -> dict:
            return {'value': [{'value': r}, {'value': g}, {'value': b}, {'value': a}]}

        textures = {
            10: {
                'id': 10,
                'name': 'CustomBase',
                'fields': {
                    'bitmap_kind': {'value': 1},
                    'has_desired_video_format': {'value': True},
                    'desired_video_format': {'value': '_32_ARGB8888'},
                },
            },
            11: {
                'id': 11,
                'name': 'CustomDetail',
                'fields': {
                    'bitmap_kind': {'value': 1},
                    'has_desired_video_format': {'value': False},
                },
            },
        }
        mat = {
            'id': 20,
            'name': 'Fancy',
            'fields': {
                'diffuse': _rgba(1, 0.5, 0.25, 0.8),
                'ambient': _rgba(0.2, 0.2, 0.2, 1),
                'specular': _rgba(0.9, 0.9, 0.9, 1),
                'emissive': _rgba(0, 0, 0, 1),
                'power': {'value': 16.0},
                'texture_0': {'value': 10},
                'texture_1': {'value': 11},
                'texture_2': {'value': 0},
                'texture_3': {'value': 0},
                'texture_blend': {'value': 2},
                'alpha_blend': {'value': 1},
                'source_blend': {'value': 5},
                'dest_blend': {'value': 6},
                'min_filter': {'value': 1},
                'mag_filter': {'value': 7},
                'address_mode': {'value': 3},
                'alpha_test': {'value': 1},
                'alpha_func': {'value': 5},
                'alpha_ref': {'value': 12},
                'two_sided': {'value': 1},
                'z_write': {'value': 0},
            },
        }
        entry = unpack_material_entry(
            mat,
            textures,
            {10: 'textures/CustomBase.png', 11: 'textures/CustomDetail.png'},
        )
        self.assertEqual(entry['texture'], 'textures/CustomBase.png')
        self.assertEqual(entry['texture_name'], 'CustomBase')
        self.assertEqual(
            entry['textures'],
            [{'slot': 1, 'path': 'textures/CustomDetail.png', 'name': 'CustomDetail'}],
        )
        self.assertEqual(entry['texture_format'], 'argb8888')
        self.assertEqual(
            entry['blend'],
            {'texture': 'modulate', 'source': 'src_alpha', 'destination': 'inv_src_alpha'},
        )
        self.assertEqual(entry['filter'], {'min': 'nearest', 'mag': 'anisotropic'})
        self.assertEqual(entry['wrap'], 'clamp')
        self.assertEqual(entry['alpha'], {'func': 'greater', 'ref': 12})
        self.assertTrue(entry['two_sided'])
        self.assertFalse(entry['z_write'])

    def test_script_graph_anchors_aliasing_and_validation_guards(self) -> None:
        objs = [
            {'id': 1, 'class_name': 'CKMaterial', 'name': 'Wood'},
            {'id': 2, 'class_name': 'CKMaterial', 'name': 'Wood'},
            {'id': 3, 'class_name': 'CKGroup', 'name': 'Floors'},
            {'id': 4, 'class_name': 'CKGroup', 'name': 'Floors'},
            {'id': 5, 'class_name': 'CK3dObject', 'name': 'Tile'},
            {'id': 6, 'class_name': 'CK3dObject', 'name': 'Tile'},
        ]
        table = ObjectAnchorTable(objs, alias_by_id={2: 1, 4: 3})
        # Deduplicated identical material and merged group resolve to occurrence 0
        self.assertEqual(table.anchor_for_id(1), {'class': 'CKMaterial', 'name': 'Wood'})
        self.assertEqual(table.anchor_for_id(2), {'class': 'CKMaterial', 'name': 'Wood'})
        self.assertEqual(table.anchor_for_id(4), {'class': 'CKGroup', 'name': 'Floors'})
        # Non-aliased duplicate objects keep distinct occurrences
        self.assertEqual(table.anchor_for_id(5), {'class': 'CK3dObject', 'name': 'Tile'})
        self.assertEqual(
            table.anchor_for_id(6), {'class': 'CK3dObject', 'name': 'Tile', 'occurrence': 1}
        )
        self.assertEqual(clean_f32(1.2345670461654663), 1.234567)

        idx = AnchorIndex([])
        with self.assertRaisesRegex(ValueError, 'schema_version'):
            compile_script_graphs_plan({'schema_version': 99, 'scripts': []}, idx, Path('a'), Path('b'))

        bad_vec = {
            'schema_version': 1,
            'scripts': [
                {
                    'sym': 's1',
                    'kind': 'graph',
                    'name': 'Bad',
                    'local_parameters': [
                        {'sym': 'p1', 'name': 'V', 'type_guid': GUID_VECTOR, 'vec3': [1.0, 2.0]},
                    ],
                }
            ],
        }
        with self.assertRaisesRegex(ValueError, 'vec3'):
            compile_script_graphs_plan(bad_vec, idx, Path('a'), Path('b'))

        bad_float = {
            'schema_version': 1,
            'scripts': [
                {
                    'sym': 's1',
                    'kind': 'graph',
                    'name': 'BadF',
                    'local_parameters': [
                        {'sym': 'p1', 'name': 'F', 'type_guid': GUID_FLOAT, 'float': float('inf')},
                    ],
                }
            ],
        }
        with self.assertRaisesRegex(ValueError, 'finite'):
            compile_script_graphs_plan(bad_float, idx, Path('a'), Path('b'))

        # Inline value synthesis creates a local param on the enclosing graph and connects it
        inline_doc = {
            'schema_version': 1,
            'scripts': [
                {
                    'sym': 's1',
                    'kind': 'graph',
                    'name': 'InlineHost',
                    'in_parameters': [
                        {
                            'sym': 'pin1',
                            'name': 'Rate',
                            'type_guid': GUID_FLOAT,
                            'inline_value': {'type_guid': GUID_FLOAT, 'float': 3.5},
                        }
                    ],
                }
            ],
        }
        plan = compile_script_graphs_plan(inline_doc, idx, Path('a'), Path('b'))
        op_kinds = [op['op'] for op in plan['operations']]
        self.assertIn('set_parameter_bytes', op_kinds)
        self.assertIn('connect_parameter', op_kinds)


class UnpackRoundTripIntegrationTests(unittest.TestCase):
    def _build_torture_nmo(self, root: Path, nmo: Nmo) -> Path:
        src_dir = root / 'src_project'
        (src_dir / 'meshes').mkdir(parents=True)
        _write_png(src_dir / 'textures' / 'marble.png', (180, 140, 110, 255))
        _write_png(src_dir / 'textures' / 'detail.png', (60, 120, 210, 200))

        # Mesh 1: mixed unassigned (no usemtl) + spaced material name + shared embedded texture material
        (src_dir / 'meshes' / 'mixed.obj').write_text(
            'v 0 0 0\nv 4 0 0\nv 4 0 4\nv 0 0 4\n'
            'vt 0 0\nvt 1 0\nvt 1 1\nvt 0 1\n'
            'vn 0 1 0\n'
            'f 1/1/1 2/2/1 3/3/1\n'
            'usemtl Custom Floor Top\n'
            'f 1/1/1 3/3/1 4/4/1\n'
            'usemtl SharedMarbleA\n'
            'f 1/1/1 4/4/1 2/2/1\n',
            encoding='utf-8',
        )
        # Mesh 2: all-zero stored normals (no `vn`)
        (src_dir / 'meshes' / 'zero_nrm.obj').write_text(
            'v -2 -2 -2\nv 2 -2 -2\nv 2 2 -2\nv -2 2 -2\n'
            'vt 0 0\nvt 1 0\nvt 1 1\nvt 0 1\n'
            'f 1/1 2/2 3/3\n'
            'f 1/1 3/3 4/4\n',
            encoding='utf-8',
        )
        # Mesh 3: uses SharedMarbleB + MultiSlot
        (src_dir / 'meshes' / 'prop.obj').write_text(
            'v 0 0 0\nv 1 0 0\nv 0 2 0\n'
            'vt 0 0\nvt 1 0\nvt 0.5 1\n'
            'vn 0 0 1\n'
            'usemtl SharedMarbleB\n'
            'f 1/1/1 2/2/1 3/3/1\n'
            'usemtl MultiSlot\n'
            'f 1/1/1 3/3/1 2/2/1\n',
            encoding='utf-8',
        )

        skew_matrix = [
            -1.0, 0.25, 0.0, 0.0,
            0.0, 1.5, 0.0, 0.0,
            0.0, 0.0, 2.0, 0.0,
            12.5, -3.0, 7.25, 1.0,
        ]
        manifest = {
            'version': 1,
            'document': {'name': 'TortureLevel', 'kind': 'objects'},
            'materials': [
                {
                    'name': 'Custom Floor Top',
                    'diffuse': [0.9, 0.8, 0.7, 1.0],
                    'ambient': [0.2, 0.2, 0.2, 1.0],
                    'specular': [0.5, 0.5, 0.5, 1.0],
                    'emissive': [0.0, 0.0, 0.0, 1.0],
                    'specular_power': 8.0,
                    'texture': 'Floor_Top_Flat.bmp',
                    'texture_save': 'external',
                    'texture_format': 'argb1555',
                    'filter': {'min': 'nearest', 'mag': 'anisotropic'},
                    'wrap': 'clamp',
                    'two_sided': True,
                    'z_write': False,
                },
                {
                    'name': 'SharedMarbleA',
                    'diffuse': [1.0, 1.0, 1.0, 1.0],
                    'texture': 'textures/marble.png',
                    'texture_name': 'MarbleAlbedo',
                    'texture_format': 'argb8888',
                },
                {
                    'name': 'SharedMarbleB',
                    'diffuse': [0.6, 0.6, 0.6, 1.0],
                    'texture': 'textures/marble.png',
                    'texture_name': 'MarbleAlbedo',
                    'texture_format': 'argb8888',
                },
                {
                    'name': 'MultiSlot',
                    'diffuse': [1.0, 1.0, 1.0, 0.9],
                    'texture': 'textures/marble.png',
                    'texture_name': 'MarbleAlbedo',
                    'textures': [{'slot': 1, 'path': 'textures/detail.png', 'name': 'DetailOverlay'}],
                    'blend': {'texture': 'modulate', 'source': 'src_alpha', 'destination': 'inv_src_alpha'},
                    'alpha': {'func': 'greater', 'ref': 10},
                },
            ],
            'groups': [
                {'name': 'Phys_Floors'},
                {'name': 'DepthTestCubes'},
                {'name': 'Empty_Group'},
                {'name': 'Sector_01'},
            ],
            'scenes': [
                {
                    'name': 'TortureLevel',
                    'objects': [
                        {
                            'name': 'Floor_Mixed',
                            'class': 'CK3dObject',
                            'mesh': {'obj': 'meshes/mixed.obj'},
                            'transform': {'position': [0.0, 0.0, 0.0]},
                            'groups': ['Phys_Floors'],
                        },
                        {
                            'name': 'Quader01',
                            'class': 'CK3dObject',
                            'mesh': {'obj': 'meshes/zero_nrm.obj'},
                            'transform': {'position': [0.0, -40.0, 0.0]},
                            'visible': False,
                            'groups': ['DepthTestCubes'],
                        },
                        {
                            'id': 'dup_parent',
                            'name': 'DupProp',
                            'class': 'CK3dObject',
                            'mesh': {'obj': 'meshes/prop.obj'},
                            'transform': {'matrix': skew_matrix},
                            'groups': ['Sector_01'],
                        },
                        {
                            'id': 'dup_sibling',
                            'name': 'DupProp',
                            'class': 'CK3dObject',
                            'mesh': {'of': 'dup_parent'},
                            'transform': {'position': [20.0, 5.0, -2.0], 'rotation_euler_deg': [0.0, 45.0, 0.0]},
                        },
                        {
                            'name': 'ChildMarker',
                            'class': 'CK3dObject',
                            'parent': 'dup_parent',
                            'transform': {'position': [14.0, -1.0, 8.0]},
                        },
                    ],
                }
            ],
        }
        (src_dir / 'manifest.json').write_text(json.dumps(manifest, indent=2), encoding='utf-8')
        level_nmo = root / 'torture_orig.nmo'
        project.pack_release(src_dir, level_nmo, nmo, compress=9, checker=None)
        return level_nmo

    @unittest.skipUnless(os.environ.get('NMO_TEST_CLI'), 'requires NMO_TEST_CLI')
    def test_torture_roundtrip_native_cli_idempotency_and_edit_repack(self) -> None:
        nmo_cli = os.environ['NMO_TEST_CLI']
        nmo = Nmo(nmo_cli)
        nmo_no_native = Nmo(nmo_cli, use_native=False)

        with tempfile.TemporaryDirectory(prefix='torture-rt-') as tmp:
            root = Path(tmp)
            orig = self._build_torture_nmo(root, nmo)

            # Generation 1: unpack -> pack -> compare (native)
            proj1 = root / 'unpacked_1'
            info1 = unpack_level(orig, proj1, nmo)
            self.assertEqual(info1['warnings'], [])
            self.assertEqual(info1['counts']['objects'], 5)
            self.assertEqual(info1['counts']['meshes'], 3)
            self.assertEqual(info1['counts']['shared_mesh_objects'], 1)
            self.assertEqual(info1['counts']['materials'], 4)
            self.assertEqual(info1['counts']['textures_embedded'], 2)
            self.assertEqual(info1['counts']['textures_external'], 1)
            self.assertEqual(info1['counts']['groups'], 4)

            repacked1 = root / 'repacked_1.nmo'
            project.pack_release(proj1, repacked1, nmo, compress=9, checker=None)
            cmp1 = compare_nmo(orig, repacked1, nmo)
            self.assertTrue(cmp1.equal, cmp1.format_report())

            # Verify texture deduplication, multi-slot binding, render flags, and parent hierarchy
            tex_objs = nmo.objects(repacked1, 'CKTexture')
            self.assertEqual(sorted(t['name'] for t in tex_objs), ['DetailOverlay', 'Floor_Top_Flat', 'MarbleAlbedo'])
            tex_by_id = {int(t['id']): t['name'] for t in tex_objs}
            mats = {m['name']: field_values(m) for m in nmo.objects(repacked1, 'CKMaterial')}
            self.assertEqual(mats['SharedMarbleA']['texture_0'], mats['SharedMarbleB']['texture_0'])
            self.assertEqual(tex_by_id[int(mats['MultiSlot']['texture_0'])], 'MarbleAlbedo')
            self.assertEqual(tex_by_id[int(mats['MultiSlot']['texture_1'])], 'DetailOverlay')
            self.assertEqual(int(mats['Custom Floor Top']['min_filter']), 1)
            self.assertEqual(int(mats['Custom Floor Top']['mag_filter']), 7)
            self.assertEqual(int(mats['Custom Floor Top']['address_mode']), 3)
            self.assertEqual(int(mats['Custom Floor Top']['z_write']), 0)
            self.assertEqual(int(mats['MultiSlot']['alpha_test']), 1)
            self.assertEqual(int(mats['MultiSlot']['alpha_ref']), 10)

            ents = nmo.objects(repacked1, 'CK3dObject')
            ent_by_id = {int(e['id']): e for e in ents}
            child = next(e for e in ents if e['name'] == 'ChildMarker')
            parent_id = int(field_values(child).get('parent') or 0)
            self.assertIn(parent_id, ent_by_id)
            self.assertEqual(ent_by_id[parent_id]['name'], 'DupProp')
            parent_mat = matrix_of(str(field_values(ent_by_id[parent_id]).get('world_matrix', '')))
            self.assertAlmostEqual(parent_mat[0], -1.0, places=4)
            self.assertAlmostEqual(parent_mat[1], 0.25, places=4)

            # Project loads cleanly through extract.scene.load_project
            loaded_scene = load_project(proj1, hidden=True)
            self.assertEqual(len(loaded_scene), 4)  # 4 objects have meshes; ChildMarker has no mesh

            # Generation 2: idempotent second round-trip
            proj2 = root / 'unpacked_2'
            unpack_level(repacked1, proj2, nmo)
            repacked2 = root / 'repacked_2.nmo'
            project.pack_release(proj2, repacked2, nmo, compress=9, checker=None)
            cmp2 = compare_nmo(repacked1, repacked2, nmo)
            self.assertTrue(cmp2.equal, cmp2.format_report())

            # Non-native CLI fallback achieves 0 diffs too
            proj_cli = root / 'unpacked_cli'
            unpack_level(orig, proj_cli, nmo_no_native)
            repacked_cli = root / 'repacked_cli.nmo'
            project.pack_release(proj_cli, repacked_cli, nmo_no_native, compress=9, checker=None)
            cmp_cli = compare_nmo(orig, repacked_cli, nmo)
            self.assertTrue(cmp_cli.equal, cmp_cli.format_report())

            # Edit an unpacked OBJ and repack -> change propagates into the repacked .nmo
            mixed_obj = proj1 / 'meshes' / 'Floor_Mixed.obj'
            self.assertTrue(mixed_obj.is_file())
            mixed_obj.write_text(
                mixed_obj.read_text(encoding='utf-8').replace('v 4 0 0', 'v 9 0 0', 1),
                encoding='utf-8',
            )
            edited = root / 'edited.nmo'
            project.pack_release(proj1, edited, nmo, compress=9, checker=None)
            cmp_edit = compare_nmo(orig, edited, nmo)
            self.assertFalse(cmp_edit.equal)
            self.assertIn('mesh', cmp_edit.counts_by_category())

    @unittest.skipUnless(os.environ.get('NMO_TEST_CLI'), 'requires NMO_TEST_CLI')
    def test_unpack_rejects_unsupported_classes_and_allows_opt_in(self) -> None:
        nmo = Nmo(os.environ['NMO_TEST_CLI'])
        with tempfile.TemporaryDirectory(prefix='unpack-unsup-') as tmp:
            root = Path(tmp)
            base = self._build_torture_nmo(root, nmo)
            with_place = root / 'with_place.nmo'
            nmo.run(
                'object', 'create', '--class', 'CKPlace', '--name', 'ExtraPlace',
                str(base), '-o', str(with_place),
            )
            with self.assertRaisesRegex(ValueError, 'CKPlace'):
                unpack_level(with_place, root / 'out_fail', nmo)
            self.assertFalse((root / 'out_fail').exists())

            info = unpack_level(with_place, root / 'out_ok', nmo, allow_unsupported=True)
            self.assertEqual(info['skipped_classes'], {'CKPlace': 1})
            self.assertTrue(any('CKPlace' in w for w in info['warnings']))

    def _build_scripted_torture_nmo(self, root: Path, nmo: Nmo) -> Path:
        src_dir = root / 'scripted_src'
        (src_dir / 'meshes').mkdir(parents=True)
        # Vertex-colored triangle (tests NativeMeshView.prelit extraction path)
        (src_dir / 'meshes' / 'vcol.obj').write_text(
            'v 0 0 0 1 0.25 0.5\n'
            'v 2 0 0 0.25 1 0.5\n'
            'v 0 0 2 0.25 0.5 1\n'
            'vt 0 0\nvt 1 0\nvt 0 1\n'
            'vn 0 1 0\n'
            'f 1/1/1 2/2/1 3/3/1\n',
            encoding='utf-8',
        )
        (src_dir / 'meshes' / 'car.obj').write_text(
            'v 0 0 0\nv 1 0 0\nv 0 1 0\n'
            'vt 0 0\nvt 1 0\nvt 0 1\n'
            'vn 0 0 1\n'
            'f 1/1/1 2/2/1 3/3/1\n',
            encoding='utf-8',
        )
        manifest = {
            'version': 1,
            'document': {'name': 'ScriptedTorture', 'kind': 'objects'},
            'groups': [
                {'name': 'Phys_Floors'},
                {'name': 'Logic_Hosts'},
                {'name': 'Trains'},
            ],
            'scenes': [
                {
                    'name': 'ScriptedTorture',
                    'objects': [
                        {
                            'name': 'VertexLit',
                            'class': 'CK3dObject',
                            'mesh': {'obj': 'meshes/vcol.obj'},
                            'transform': {'position': [0.0, 0.0, 0.0]},
                            'groups': ['Phys_Floors'],
                        },
                        {
                            'id': 'car_0',
                            'name': 'TrainCar',
                            'class': 'CK3dObject',
                            'mesh': {'obj': 'meshes/car.obj'},
                            'transform': {'position': [10.0, 0.0, 0.0]},
                            'groups': ['Trains'],
                        },
                        {
                            'id': 'car_1',
                            'name': 'TrainCar',
                            'class': 'CK3dObject',
                            'mesh': {'of': 'car_0'},
                            'transform': {'position': [20.0, 0.0, 0.0]},
                            'groups': ['Trains'],
                        },
                        {
                            'name': 'LookTarget',
                            'class': 'CK3dEntity',
                            'transform': {'position': [15.0, 2.0, 0.0]},
                        },
                        {
                            'name': 'MainCam',
                            'class': 'CKCamera',
                            'transform': {'position': [0.0, 8.0, 12.0]},
                            'camera': {'fov': 0.9, 'near': 0.5, 'far': 800.0},
                        },
                        {
                            'name': 'AimCam',
                            'class': 'CKTargetCamera',
                            'transform': {'position': [5.0, 12.0, 25.0]},
                            'camera': {'fov': 0.75, 'near': 1.0, 'far': 600.0, 'target': 'LookTarget'},
                        },
                        {
                            'name': 'SunLight',
                            'class': 'CKLight',
                            'transform': {'position': [0.0, 30.0, 0.0]},
                            'light': {'type': 'directional', 'diffuse': [1.0, 0.95, 0.85, 1.0], 'range': 1000.0},
                        },
                        {
                            'name': 'SpotLight',
                            'class': 'CKTargetLight',
                            'transform': {'position': [10.0, 15.0, 10.0]},
                            'light': {'type': 'spot', 'diffuse': [0.4, 0.7, 1.0, 1.0], 'range': 250.0, 'target': 'LookTarget'},
                        },
                        {
                            'name': 'Dispatcher',
                            'class': 'CKBeObject',
                            'fields': {'has_single_activity': 'true', 'single_activity_flags': '65'},
                            'groups': ['Logic_Hosts'],
                        },
                        {
                            'name': 'Waypoints',
                            'class': 'CKDataArray',
                            'fields': {'key_column': '0'},
                            'groups': ['Logic_Hosts'],
                        },
                    ],
                }
            ],
        }
        (src_dir / 'manifest.json').write_text(json.dumps(manifest, indent=2), encoding='utf-8')

        data_arrays_doc = {
            'schema_version': 1,
            'arrays': [
                {
                    'target': {'class': 'CKDataArray', 'name': 'Waypoints'},
                    'columns': [
                        {'name': 'Idx', 'type': 'int'},
                        {'name': 'Speed', 'type': 'float'},
                        {'name': 'Tag', 'type': 'string'},
                        {'name': 'Node', 'type': 'object'},
                        {'name': 'Offset', 'type': 'parameter', 'parameter': GUID_VECTOR},
                        {'name': 'ObjParam', 'type': 'parameter', 'parameter': '{5B8A05D5-31EA28D4}'},
                        {'name': 'StrParam', 'type': 'parameter', 'parameter': GUID_STRING},
                    ],
                    'rows': [
                        [
                            1,
                            1.234567,
                            'station_a',
                            {'class': 'CK3dObject', 'name': 'TrainCar', 'occurrence': 1},
                            '(1, 2.5, -3)',
                            {'object': {'class': 'CK3dObject', 'name': 'TrainCar', 'occurrence': 1}},
                            'note alpha',
                        ],
                        [2, 0.0, '', None, '(4, 5, 6)', {'object': None}, ''],
                    ],
                }
            ],
        }
        (src_dir / DATA_ARRAYS_FILE).write_text(json.dumps(data_arrays_doc, indent=2), encoding='utf-8')

        guid_3dobj = '{5B8A05D5-31EA28D4}'
        guid_mesh = '{24535345-65D15229}'
        guid_script = '{7EA4176D-1B405D30}'
        script_graphs_doc = {
            'schema_version': 1,
            'scripts': [
                {
                    'sym': 's_main',
                    'kind': 'graph',
                    'name': 'MainController',
                    'owner': {'class': 'CKBeObject', 'name': 'Dispatcher'},
                    'flags': 0x4002,
                    'has_activity': True,
                    'activity_flags': 65,
                    'inputs': [{'sym': 'io_s_in', 'name': 'Start', 'active': True}],
                    'outputs': [{'sym': 'io_s_out', 'name': 'Done'}],
                    'local_parameters': [
                        {'sym': 'p_this', 'name': 'This', 'kind': 'this'},
                        {'sym': 'p_speed', 'name': 'Speed', 'type_guid': GUID_FLOAT, 'float': 42.25},
                        {'sym': 'p_flag', 'name': 'Enabled', 'type_guid': GUID_BOOL, 'bool': True},
                        {'sym': 'p_vec', 'name': 'AnchorPos', 'type_guid': GUID_VECTOR, 'vec3': [1.5, -2.25, 3.75]},
                        {'sym': 'p_label', 'name': 'Label', 'type_guid': GUID_STRING, 'string': 'Express'},
                        {'sym': 'p_msg', 'name': 'Signal', 'type_guid': GUID_MESSAGE, 'message': 'TrainArrived'},
                        {
                            'sym': 'p_cars',
                            'name': 'CarList',
                            'type_guid': GUID_OBJECTARRAY,
                            'object_array': [
                                {'class': 'CK3dObject', 'name': 'TrainCar'},
                                None,
                                {'class': 'CK3dObject', 'name': 'TrainCar', 'occurrence': 1},
                            ],
                        },
                        {
                            'sym': 'p_mesh',
                            'name': 'CarMesh',
                            'type_guid': guid_mesh,
                            'object': {'class': 'CKMesh', 'of_entity': {'class': 'CK3dObject', 'name': 'TrainCar'}},
                        },
                        {
                            'sym': 'p_target_car',
                            'name': 'TargetCar',
                            'type_guid': guid_3dobj,
                            'object': {'class': 'CK3dObject', 'name': 'TrainCar', 'occurrence': 1},
                        },
                        {
                            'sym': 'p_other_script',
                            'name': 'HelperRef',
                            'type_guid': guid_script,
                            'graph_ref': 's_helper',
                        },
                        {'sym': 'p_a', 'name': 'A', 'type_guid': GUID_INT, 'int': 7},
                        {'sym': 'p_b', 'name': 'B', 'type_guid': GUID_INT, 'int': 5},
                        {'sym': 'p_sum', 'name': 'Sum', 'type_guid': GUID_INT, 'int': 0},
                        {'sym': 'p_custom_dst', 'name': 'CustomOutSink', 'type_guid': GUID_FLOAT, 'float': 0.0},
                    ],
                    'operations': [
                        {
                            'sym': 'op_add',
                            'operation_guid': '{33CC6B49-3589282B}',
                            'in1': {'sym': 'op_in1', 'type_guid': GUID_INT, 'source': 'p_a'},
                            'in2': {'sym': 'op_in2', 'type_guid': GUID_INT, 'source': 'p_b'},
                            'out': {'sym': 'op_out', 'type_guid': GUID_INT, 'destinations': ['p_sum']},
                        }
                    ],
                    'sub_behaviors': [
                        {
                            'sym': 'g_sub',
                            'kind': 'graph',
                            'name': 'SubPhase',
                            'flags': 0,
                            'inputs': [{'sym': 'io_sub_in', 'name': 'In'}],
                            'outputs': [{'sym': 'io_sub_out', 'name': 'Out'}],
                            'in_parameters': [{'ref': 'p_bb_in'}],
                            'sub_behaviors': [
                                {
                                    'sym': 'bb_custom',
                                    'kind': 'bb',
                                    'name': 'CustomMover',
                                    'block_guid': '{DEADBEEF-CAFEBABE}',
                                    'flags': 0x48001,
                                    'compatible_class': 33,
                                    'block_version': 65536,
                                    'inputs': [{'sym': 'io_bb_in', 'name': 'Run'}],
                                    'outputs': [{'sym': 'io_bb_out', 'name': 'Finished'}],
                                    'target_parameter': {
                                        'sym': 'p_bb_tgt',
                                        'name': 'Target',
                                        'type_guid': guid_3dobj,
                                        'source': 'p_target_car',
                                    },
                                    'in_parameters': [
                                        {
                                            'sym': 'p_bb_in',
                                            'name': 'Velocity',
                                            'type_guid': GUID_FLOAT,
                                            'source': 'p_speed',
                                        },
                                        {
                                            'sym': 'p_bb_msg',
                                            'name': 'Msg',
                                            'type_guid': GUID_MESSAGE,
                                            'source': 'p_msg',
                                        },
                                        {
                                            'sym': 'p_bb_arr',
                                            'name': 'Cars',
                                            'type_guid': GUID_OBJECTARRAY,
                                            'source': 'p_cars',
                                        },
                                    ],
                                    'out_parameters': [
                                        {
                                            'sym': 'p_bb_out',
                                            'name': 'Travelled',
                                            'type_guid': GUID_FLOAT,
                                            'float': 0.0,
                                            'destinations': ['p_custom_dst'],
                                        }
                                    ],
                                    'local_parameters': [
                                        {
                                            'sym': 'p_bb_set',
                                            'name': 'Loop',
                                            'kind': 'setting',
                                            'type_guid': GUID_BOOL,
                                            'bool': True,
                                        }
                                    ],
                                }
                            ],
                            'links': [
                                {'from': 'io_sub_in', 'to': 'io_bb_in'},
                                {'from': 'io_bb_out', 'to': 'io_sub_out', 'delay': 2},
                            ],
                        }
                    ],
                    'links': [
                        {'from': 'io_s_in', 'to': 'io_sub_in'},
                        {'from': 'io_sub_out', 'to': 'io_s_out'},
                    ],
                },
                {
                    'sym': 's_helper',
                    'kind': 'graph',
                    'name': 'CarHelperScript',
                    'owner': {'class': 'CK3dObject', 'name': 'TrainCar', 'occurrence': 1},
                    'flags': 0x4002,
                    'inputs': [{'sym': 'io_h_in', 'name': 'Trigger'}],
                },
                {
                    'sym': 's_unowned',
                    'kind': 'graph',
                    'name': 'StandaloneScript',
                    'owner': None,
                    'flags': 0x4002,
                    'inputs': [{'sym': 'io_u_in', 'name': 'Boot'}],
                },
            ],
        }
        (src_dir / SCRIPT_GRAPHS_FILE).write_text(json.dumps(script_graphs_doc, indent=2), encoding='utf-8')

        level_nmo = root / 'scripted_orig.nmo'
        project.pack_release(src_dir, level_nmo, nmo, compress=9, checker=None)
        return level_nmo

    @unittest.skipUnless(os.environ.get('NMO_TEST_CLI'), 'requires NMO_TEST_CLI')
    def test_scripted_and_extra_classes_torture_roundtrip(self) -> None:
        nmo_cli = os.environ['NMO_TEST_CLI']
        nmo = Nmo(nmo_cli)
        nmo_no_native = Nmo(nmo_cli, use_native=False)

        with tempfile.TemporaryDirectory(prefix='scripted-rt-') as tmp:
            root = Path(tmp)
            orig = self._build_scripted_torture_nmo(root, nmo)

            # Generation 1: unpack -> pack -> compare (native)
            proj1 = root / 'unpacked_1'
            info1 = unpack_level(orig, proj1, nmo)
            self.assertEqual(info1['warnings'], [])
            self.assertEqual(info1['counts']['objects'], 10)
            self.assertEqual(info1['counts']['scripts'], 3)
            self.assertEqual(info1['counts']['behaviors'], 5)
            self.assertEqual(info1['counts']['data_arrays'], 1)
            self.assertTrue((proj1 / SCRIPT_GRAPHS_FILE).is_file())
            self.assertTrue((proj1 / DATA_ARRAYS_FILE).is_file())
            proj_inputs = project.inputs(proj1)
            self.assertIn(SCRIPT_GRAPHS_FILE, proj_inputs)
            self.assertIn(DATA_ARRAYS_FILE, proj_inputs)
            # Clean float32 & rebound object-mode parameter cells in unpacked data_arrays.json
            unpacked_da = json.loads((proj1 / DATA_ARRAYS_FILE).read_text(encoding='utf-8'))
            self.assertEqual(unpacked_da['arrays'][0]['rows'][0][1], 1.234567)
            self.assertEqual(
                unpacked_da['arrays'][0]['rows'][0][5],
                {'object': {'class': 'CK3dObject', 'name': 'TrainCar', 'occurrence': 1}},
            )
            self.assertEqual(unpacked_da['arrays'][0]['rows'][0][6], 'note alpha')
            self.assertEqual(unpacked_da['arrays'][0]['rows'][1][5], {'object': None})
            # Strictly NO binary .nmo sidecars anywhere in the unpacked project folder
            self.assertEqual(list(proj1.rglob('*.nmo')) + list(proj1.rglob('*.NMO')), [])

            repacked1 = root / 'repacked_1.nmo'
            project.pack_release(proj1, repacked1, nmo, compress=9, checker=None)
            cmp1 = compare_nmo(orig, repacked1, nmo)
            self.assertTrue(cmp1.equal, cmp1.format_report())

            # Verify rebound CKDataArray, cameras, lights, vertex colors, custom BB, delay, op, OBJECTARRAY, mesh & script refs
            objs = nmo.data('object', 'list', str(repacked1))['objects']
            cars = [o for o in objs if o['class_name'] == 'CK3dObject' and o['name'] == 'TrainCar']
            self.assertEqual(len(cars), 2)
            car0_id, car1_id = int(cars[0]['id']), int(cars[1]['id'])

            da_obj = next(o for o in nmo.objects(repacked1, 'CKDataArray') if o['class_name'] == 'CKDataArray')
            self.assertEqual(int(field_values(da_obj)['key_column']), 0)
            da_dump = nmo.data('data', 'dump', '--id', str(da_obj['id']), str(repacked1))
            self.assertEqual(da_dump['rows'][0][0], 1)
            self.assertAlmostEqual(float(da_dump['rows'][0][1]), 1.234567, places=6)
            self.assertEqual(da_dump['rows'][0][2:4], ['station_a', car1_id])
            self.assertEqual(da_dump['rows'][1][:4], [2, 0.0, '', 0])
            vec_p0 = nmo.data('parameter', 'show', str(da_dump['rows'][0][4]), str(repacked1))
            self.assertEqual(vec_p0['value'], '(1, 2.5, -3)')
            obj_p0 = nmo.data('parameter', 'show', str(da_dump['rows'][0][5]), str(repacked1))
            self.assertTrue(str(obj_p0['value']).startswith(f'#{car1_id} '), obj_p0)
            obj_p1 = nmo.data('parameter', 'show', str(da_dump['rows'][1][5]), str(repacked1))
            self.assertEqual(obj_p1['value'], '(null)')
            str_p0 = nmo.data('parameter', 'show', str(da_dump['rows'][0][6]), str(repacked1))
            self.assertEqual(str_p0['value'], '"note alpha"')

            # Vertex colors survived the native NativeMeshView.prelit fast path
            vlit_ent = next(
                o for o in nmo.objects(repacked1, 'CK3dObject')
                if o['class_name'] == 'CK3dObject' and o['name'] == 'VertexLit'
            )
            vlit_mesh_id = int(field_values(vlit_ent)['current_mesh'])
            vlit_mesh = nmo.data('object', 'export', '--id', str(vlit_mesh_id), str(repacked1))['objects'][0]
            vcols = {f['name']: f for f in vlit_mesh['fields']}.get('vertex_colors', {}).get('items') or []
            self.assertEqual(len(vcols), 3)
            self.assertTrue(any(c != 0xFFFFFFFF for c in vcols))

            # Cameras & Lights preserved targets and settings
            aim_cam = next(o for o in nmo.objects(repacked1, 'CKTargetCamera') if o['class_name'] == 'CKTargetCamera')
            look_tgt = next(o for o in objs if o['class_name'] == 'CK3dEntity' and o['name'] == 'LookTarget')
            self.assertAlmostEqual(float(field_values(aim_cam)['fov']), 0.75, places=3)
            self.assertEqual(int(field_values(aim_cam)['target']), int(look_tgt['id']))

            spot = next(o for o in nmo.objects(repacked1, 'CKTargetLight') if o['class_name'] == 'CKTargetLight')
            self.assertEqual(int(field_values(spot)['target']), int(look_tgt['id']))

            # Delayed link, custom BB GUID, CKParameterOperation, OBJECTARRAY, CKMesh ref, cross-script ref
            links = [o for o in nmo.objects(repacked1, 'CKBehaviorLink') if o['class_name'] == 'CKBehaviorLink']
            self.assertIn(2, [int(field_values(l)['initial_activation_delay']) for l in links])

            custom_bb = next(
                o for o in nmo.objects(repacked1, 'CKBehavior')
                if o['class_name'] == 'CKBehavior' and o['name'] == 'CustomMover'
            )
            self.assertEqual(field_values(custom_bb)['block_guid'].upper(), '{DEADBEEF-CAFEBABE}')

            ops = [o for o in nmo.objects(repacked1, 'CKParameterOperation') if o['class_name'] == 'CKParameterOperation']
            self.assertEqual(len(ops), 1)
            self.assertEqual(field_values(ops[0])['operation_guid'].upper(), '{33CC6B49-3589282B}')

            locals_by_name = {
                o['name']: o
                for o in nmo.objects(repacked1, 'CKParameter')
                if o['class_name'] == 'CKParameterLocal'
            }
            helper_script = next(
                o for o in objs if o['class_name'] == 'CKBehavior' and o['name'] == 'CarHelperScript'
            )
            self.assertEqual(int(field_values(locals_by_name['HelperRef'])['object_ref']), int(helper_script['id']))
            car0_ent = next(
                o for o in nmo.objects(repacked1, 'CK3dObject')
                if int(o['id']) == car0_id
            )
            self.assertEqual(
                int(field_values(locals_by_name['CarMesh'])['object_ref']),
                int(field_values(car0_ent)['current_mesh']),
            )
            self.assertEqual(
                nmo.data('parameter', 'show', str(locals_by_name['Signal']['id']), str(repacked1))['value'],
                '"TrainArrived"',
            )
            self.assertEqual(int(field_values(locals_by_name['This'])['is_myself']), 1)
            self.assertEqual(int(field_values(locals_by_name['Loop'])['is_setting']), 1)

            # Generation 2: idempotent second round-trip
            proj2 = root / 'unpacked_2'
            unpack_level(repacked1, proj2, nmo)
            sg2 = json.loads((proj2 / SCRIPT_GRAPHS_FILE).read_text(encoding='utf-8'))
            main_script = next(s for s in sg2['scripts'] if s['name'] == 'MainController')
            car_list_param = next(
                p for p in main_script['local_parameters'] if p['name'] == 'CarList'
            )
            self.assertEqual(
                car_list_param['object_array'],
                [
                    {'class': 'CK3dObject', 'name': 'TrainCar'},
                    None,
                    {'class': 'CK3dObject', 'name': 'TrainCar', 'occurrence': 1},
                ],
            )
            repacked2 = root / 'repacked_2.nmo'
            project.pack_release(proj2, repacked2, nmo, compress=9, checker=None)
            cmp2 = compare_nmo(repacked1, repacked2, nmo)
            self.assertTrue(cmp2.equal, cmp2.format_report())

            # Non-native CLI fallback achieves 0 diffs too
            proj_cli = root / 'unpacked_cli'
            unpack_level(orig, proj_cli, nmo_no_native)
            repacked_cli = root / 'repacked_cli.nmo'
            project.pack_release(proj_cli, repacked_cli, nmo_no_native, compress=9, checker=None)
            cmp_cli = compare_nmo(orig, repacked_cli, nmo)
            self.assertTrue(cmp_cli.equal, cmp_cli.format_report())

            # Edit script_graphs.json + data_arrays.json + OBJ and repack
            sg_path = proj1 / SCRIPT_GRAPHS_FILE
            sg_text = sg_path.read_text(encoding='utf-8')
            self.assertIn('42.25', sg_text)
            sg_path.write_text(sg_text.replace('42.25', '99.5', 1), encoding='utf-8')

            da_path = proj1 / DATA_ARRAYS_FILE
            da_text = da_path.read_text(encoding='utf-8')
            da_path.write_text(da_text.replace('station_a', 'station_z', 1), encoding='utf-8')

            edited = root / 'edited_scripted.nmo'
            project.pack_release(proj1, edited, nmo, compress=9, checker=None)
            edited_locals = {
                o['name']: o
                for o in nmo.objects(edited, 'CKParameter')
                if o['class_name'] == 'CKParameterLocal'
            }
            self.assertEqual(
                nmo.data('parameter', 'show', str(edited_locals['Speed']['id']), str(edited))['value'],
                '99.5',
            )
            edited_da = next(o for o in nmo.objects(edited, 'CKDataArray') if o['class_name'] == 'CKDataArray')
            edited_dump = nmo.data('data', 'dump', '--id', str(edited_da['id']), str(edited))
            self.assertEqual(edited_dump['rows'][0][2], 'station_z')
            # compare_nmo reports both the script and data_array diffs explicitly
            cmp_edited = compare_nmo(orig, edited, nmo)
            self.assertFalse(cmp_edited.equal)
            self.assertEqual(set(cmp_edited.counts_by_category()), {'script', 'data_array'})

            # Editing camera FOV in manifest.json is also caught by compare_nmo
            mf_path = proj1 / 'manifest.json'
            mf = json.loads(mf_path.read_text(encoding='utf-8'))
            for obj in mf['scenes'][0]['objects']:
                if obj['name'] == 'AimCam':
                    obj['camera']['fov'] = 1.1
                elif obj['name'] == 'SpotLight':
                    obj['light']['range'] = 400.0
            mf_path.write_text(json.dumps(mf, indent=2), encoding='utf-8')
            edited_cl = root / 'edited_cam_light.nmo'
            project.pack_release(proj1, edited_cl, nmo, compress=9, checker=None)
            cmp_cl = compare_nmo(orig, edited_cl, nmo)
            self.assertEqual(
                set(cmp_cl.counts_by_category()),
                {'script', 'data_array', 'camera', 'light'},
            )

    @unittest.skipUnless(os.environ.get('NMO_TEST_CLI'), 'requires NMO_TEST_CLI')
    def test_unpack_avoids_obj_id_collision_with_literal_name(self) -> None:
        nmo = Nmo(os.environ['NMO_TEST_CLI'])
        with tempfile.TemporaryDirectory(prefix='unpack-idcol-') as tmp:
            root = Path(tmp)
            src_dir = root / 'src'
            src_dir.mkdir()
            manifest = {
                'version': 1,
                'document': {'name': 'Col', 'kind': 'objects'},
                'scenes': [
                    {
                        'name': 'Col',
                        'objects': [
                            {'id': 'a', 'name': 'Dup', 'class': 'CK3dEntity', 'transform': {'position': [1, 0, 0]}},
                            {'id': 'b', 'name': 'Dup', 'class': 'CK3dEntity', 'transform': {'position': [2, 0, 0]}},
                            {'name': 'obj_1', 'class': 'CK3dEntity', 'transform': {'position': [9, 0, 0]}},
                            {'name': 'ChildOfLiteral', 'class': 'CK3dEntity', 'parent': 'obj_1', 'transform': {'position': [9, 1, 0]}},
                        ],
                    }
                ],
            }
            (src_dir / 'manifest.json').write_text(json.dumps(manifest, indent=2), encoding='utf-8')
            orig = root / 'orig.nmo'
            project.pack_release(src_dir, orig, nmo, compress=0, checker=None)

            proj = root / 'unpacked'
            unpack_level(orig, proj, nmo)
            unpacked_mf = json.loads((proj / 'manifest.json').read_text(encoding='utf-8'))
            dup_ids = [o['id'] for o in unpacked_mf['scenes'][0]['objects'] if o['name'] == 'Dup']
            self.assertNotIn('obj_1', dup_ids)

            repacked = root / 'repacked.nmo'
            project.pack_release(proj, repacked, nmo, compress=0, checker=None)
            ents = {int(o['id']): o for o in nmo.objects(repacked, 'CK3dEntity') if o['class_name'] == 'CK3dEntity'}
            child = next(o for o in ents.values() if o['name'] == 'ChildOfLiteral')
            parent = ents[int(field_values(child)['parent'])]
            self.assertEqual(parent['name'], 'obj_1')

    @unittest.skipUnless(os.environ.get('NMO_TEST_CLI'), 'requires NMO_TEST_CLI')
    def test_cli_unpack_verify_roundtrip_overwrite_and_compare(self) -> None:
        nmo_cli = os.environ['NMO_TEST_CLI']
        nmo = Nmo(nmo_cli)
        with tempfile.TemporaryDirectory(prefix='unpack-cli-') as tmp:
            root = Path(tmp)
            orig = self._build_torture_nmo(root, nmo)
            proj = root / 'proj'

            res = subprocess.run(
                [
                    sys.executable, '-m', 'ballance', 'unpack', str(orig),
                    '-o', str(proj), '--verify-roundtrip', '--json', '--nmo', nmo_cli,
                ],
                capture_output=True, text=True, check=False,
             encoding='utf-8', errors='replace')
            self.assertEqual(res.returncode, 0, res.stdout + res.stderr)
            payload = json.loads(res.stdout)
            self.assertTrue(payload['roundtrip']['equal'])
            self.assertEqual(payload['roundtrip']['diff_count'], 0)

            # Second unpack without --overwrite must fail cleanly
            res_dup = subprocess.run(
                [
                    sys.executable, '-m', 'ballance', 'unpack', str(orig),
                    '-o', str(proj), '--nmo', nmo_cli,
                ],
                capture_output=True, text=True, check=False,
             encoding='utf-8', errors='replace')
            self.assertNotEqual(res_dup.returncode, 0)

            # With --overwrite it succeeds
            res_ow = subprocess.run(
                [
                    sys.executable, '-m', 'ballance', 'unpack', str(orig),
                    '-o', str(proj), '--overwrite', '--nmo', nmo_cli,
                ],
                capture_output=True, text=True, check=False,
             encoding='utf-8', errors='replace')
            self.assertEqual(res_ow.returncode, 0, res_ow.stdout + res_ow.stderr)

            # Verify CLI compare works end-to-end (both MATCH and DIFF)
            repacked = root / 'repacked.nmo'
            project.pack_release(proj, repacked, nmo, compress=9, checker=None)
            res_cmp = subprocess.run(
                [
                    sys.executable, '-m', 'ballance', 'compare',
                    str(orig), str(repacked), '--nmo', nmo_cli,
                ],
                capture_output=True, text=True, check=False,
             encoding='utf-8', errors='replace')
            self.assertEqual(res_cmp.returncode, 0, res_cmp.stdout + res_cmp.stderr)
            self.assertIn('MATCH', res_cmp.stdout)

    def test_zero_normals_stored_unit_native_view_scene_and_obj(self) -> None:
        import struct
        from ballance.core.nmo_native import NativeMeshView, parse_bool_field
        from ballance.extract.scene import _mesh_view_indexed
        from ballance.extract.unpack import _write_mesh_obj

        self.assertTrue(parse_bool_field(True))
        self.assertTrue(parse_bool_field('true'))
        self.assertTrue(parse_bool_field(1))
        self.assertFalse(parse_bool_field(False))
        self.assertFalse(parse_bool_field('false'))
        self.assertFalse(parse_bool_field(0))
        self.assertFalse(parse_bool_field(None))

        vbytes = b''.join(
            struct.pack('<8f', px, py, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0)
            for px, py in ((0.0, 0.0), (1.0, 0.0), (0.0, 1.0))
        )
        ibytes = struct.pack('<3H', 0, 1, 2)
        omitted_view = NativeMeshView(
            id=1, name='Omitted', flags=0x0A, vertex_count=3, face_count=1,
            material_group_count=0, vertices_bytes=vbytes, indices_bytes=ibytes,
            face_materials=(0,), material_ids=(), zero_normals_stored=False,
        )
        explicit_view = NativeMeshView(
            id=2, name='ExplicitZero', flags=0x0A, vertex_count=3, face_count=1,
            material_group_count=0, vertices_bytes=vbytes, indices_bytes=ibytes,
            face_materials=(0,), material_ids=(), zero_normals_stored=True,
        )
        _, omitted_nrms, _, _ = _mesh_view_indexed(omitted_view, {})
        _, explicit_nrms, _, _ = _mesh_view_indexed(explicit_view, {})
        self.assertAlmostEqual(omitted_nrms[0][2], 1.0, places=5)
        self.assertEqual(explicit_nrms, [(0.0, 0.0, 0.0)] * 3)

        with tempfile.TemporaryDirectory(prefix='zero-nrm-unit-') as tmp:
            root = Path(tmp)
            p_omit = root / 'omit.obj'
            p_zero = root / 'zero.obj'
            self.assertTrue(_write_mesh_obj(omitted_view, p_omit, {}))
            self.assertTrue(_write_mesh_obj(explicit_view, p_zero, {}))
            self.assertNotIn('vn ', p_omit.read_text(encoding='utf-8'))
            self.assertIn('f 1/1 2/2 3/3', p_omit.read_text(encoding='utf-8'))
            zero_txt = p_zero.read_text(encoding='utf-8')
            self.assertIn('vn 0 0 0', zero_txt)
            self.assertIn('f 1/1/1 2/2/2 3/3/3', zero_txt)

    @unittest.skipUnless(os.environ.get('NMO_TEST_CLI'), 'requires NMO_TEST_CLI')
    def test_zero_normals_stored_roundtrip_native_and_cli(self) -> None:
        from ballance.core.nmo_native import parse_bool_field
        from ballance.extract.scene import load as load_scene

        nmo_cli = os.environ['NMO_TEST_CLI']
        with tempfile.TemporaryDirectory(prefix='zero-nrm-rt-') as tmp:
            root = Path(tmp)
            explicit_src = root / 'src_explicit'
            omitted_src = root / 'src_omitted'
            explicit_src.mkdir()
            omitted_src.mkdir()
            manifest = {
                'version': 1,
                'document': {'name': 'ZeroNrm', 'kind': 'objects'},
                'scenes': [
                    {
                        'name': 'ZeroNrm',
                        'objects': [
                            {'name': 'Tri', 'class': 'CK3dObject', 'mesh': {'obj': 'tri.obj'}}
                        ],
                    }
                ],
            }
            (explicit_src / 'manifest.json').write_text(json.dumps(manifest), encoding='utf-8')
            (omitted_src / 'manifest.json').write_text(json.dumps(manifest), encoding='utf-8')
            (explicit_src / 'tri.obj').write_text(
                'v 0 0 0\nv 1 0 0\nv 0 1 0\nvt 0 0\nvn 0 0 0\nf 1/1/1 2/1/1 3/1/1\n',
                encoding='utf-8',
            )
            (omitted_src / 'tri.obj').write_text(
                'v 0 0 0\nv 1 0 0\nv 0 1 0\nvt 0 0\nf 1/1 2/1 3/1\n',
                encoding='utf-8',
            )
            nmo_default = Nmo(nmo_cli)
            explicit_nmo = root / 'explicit.nmo'
            omitted_nmo = root / 'omitted.nmo'
            project.pack_release(explicit_src, explicit_nmo, nmo_default, compress=0, checker=None)
            project.pack_release(omitted_src, omitted_nmo, nmo_default, compress=0, checker=None)

            for label, mode_nmo in (
                ('default', Nmo(nmo_cli)),
                ('cli', Nmo(nmo_cli, use_native=False)),
            ):
                with self.subTest(mode=label):
                    unp_exp = root / f'unp_exp_{label}'
                    unp_omi = root / f'unp_omi_{label}'
                    unpack_level(explicit_nmo, unp_exp, mode_nmo)
                    unpack_level(omitted_nmo, unp_omi, mode_nmo)
                    exp_obj = (unp_exp / 'meshes' / 'Tri.obj').read_text(encoding='utf-8')
                    omi_obj = (unp_omi / 'meshes' / 'Tri.obj').read_text(encoding='utf-8')
                    self.assertIn('vn 0 0 0', exp_obj)
                    self.assertNotIn('vn ', omi_obj)

                    rep_exp = root / f'rep_exp_{label}.nmo'
                    rep_omi = root / f'rep_omi_{label}.nmo'
                    project.pack_release(unp_exp, rep_exp, mode_nmo, compress=0, checker=None)
                    project.pack_release(unp_omi, rep_omi, mode_nmo, compress=0, checker=None)

                    exp_mesh = mode_nmo.objects(rep_exp, 'CKMesh')[0]
                    omi_mesh = mode_nmo.objects(rep_omi, 'CKMesh')[0]
                    self.assertTrue(parse_bool_field(field_values(exp_mesh).get('zero_normals_stored')))
                    self.assertFalse(parse_bool_field(field_values(omi_mesh).get('zero_normals_stored')))

                    self.assertEqual(compare_nmo(explicit_nmo, rep_exp, mode_nmo).diffs, [])
                    self.assertEqual(compare_nmo(omitted_nmo, rep_omi, mode_nmo).diffs, [])
                    cross = compare_nmo(explicit_nmo, omitted_nmo, mode_nmo)
                    self.assertTrue(
                        any('zero_normals_stored' in d.message for d in cross.diffs),
                        cross.diffs,
                    )

                    sc_exp = load_scene(explicit_nmo, mode_nmo)
                    sc_omi = load_scene(omitted_nmo, mode_nmo)
                    self.assertEqual(list(sc_exp[0].triangles[0].normals), [(0.0, 0.0, 0.0)] * 3)
                    self.assertAlmostEqual(sc_omi[0].triangles[0].normals[0][2], 1.0, places=5)

    @unittest.skipUnless(os.environ.get('NMO_TEST_CLI'), 'requires NMO_TEST_CLI')
    def test_pack_release_optimize_and_uncompressed_mode(self) -> None:
        import struct
        from ballance.core.obj import Mesh

        nmo = Nmo(os.environ['NMO_TEST_CLI'])
        with tempfile.TemporaryDirectory(prefix='pack-opt-') as tmp:
            root = Path(tmp)
            proj = root / 'proj'
            proj.mkdir()

            # Unshared quad with interleaved materials and unused material slot
            (proj / 'unshared.obj').write_text(
                '\n'.join(
                    [
                        'usemtl Unused',
                        'usemtl MatB',
                        'v 0 0 0', 'vt 0 0', 'vn 0 0 1',
                        'v 1 0 0', 'vt 1 0', 'vn 0 0 1',
                        'v 0 1 0', 'vt 0 1', 'vn 0 0 1',
                        'f 1/1/1 2/2/2 3/3/3',
                        'usemtl MatA',
                        'v 1 0 0', 'vt 1 0', 'vn 0 0 1',
                        'v 1 1 0', 'vt 1 1', 'vn 0 0 1',
                        'v 0 1 0', 'vt 0 1', 'vn 0 0 1',
                        'f 4/4/4 5/5/5 6/6/6',
                        'usemtl MatB',
                        'v 0 1 0', 'vt 0 1', 'vn 0 0 1',
                        'v 1 1 0', 'vt 1 1', 'vn 0 0 1',
                        'v 0 2 0', 'vt 0 2', 'vn 0 0 1',
                        'f 7/7/7 8/8/8 9/9/9',
                    ]
                )
                + '\n',
                encoding='utf-8',
            )
            # Explicit zero-normal mesh must keep zero_normals_stored=True
            (proj / 'zero_n.obj').write_text(
                'usemtl MatA\nv 0 0 0\nv 1 0 0\nv 0 1 0\nvt 0 0\nvn 0 0 0\nf 1/1/1 2/1/1 3/1/1\n',
                encoding='utf-8',
            )
            # Mesh.write groups interleaved faces stably by material
            m = Mesh()
            m.triangle('MatB', (0, 0, 1), ((0, 0, 0), (0, 0)), ((1, 0, 0), (1, 0)), ((0, 1, 0), (0, 1)))
            m.triangle('MatA', (0, 0, 1), ((1, 0, 0), (1, 0)), ((1, 1, 0), (1, 1)), ((0, 1, 0), (0, 1)))
            m.triangle('MatB', (0, 0, 1), ((0, 1, 0), (0, 1)), ((1, 1, 0), (1, 1)), ((0, 2, 0), (0, 2)))
            m.write(proj / 'grouped.obj')
            grouped_usemtls = [
                ln for ln in (proj / 'grouped.obj').read_text(encoding='utf-8').splitlines()
                if ln.startswith('usemtl ')
            ]
            self.assertEqual(grouped_usemtls, ['usemtl MatB', 'usemtl MatA'])

            manifest = {
                'version': 1,
                'document': {'name': 'OptTest', 'kind': 'objects'},
                'materials': [
                    {'name': 'Unused', 'diffuse': [1, 1, 1, 1]},
                    {'name': 'MatA', 'diffuse': [1, 0, 0, 1]},
                    {'name': 'MatB', 'diffuse': [0, 1, 0, 1]},
                ],
                'groups': [
                    {'name': 'Shadow'},
                    {'name': 'DepthTestCubes'},
                    {'name': 'Phys_FloorStopper'},
                ],
                'scenes': [
                    {
                        'name': 'OptTest',
                        'objects': [
                            {'name': 'Plain1', 'class': 'CK3dObject', 'mesh': {'obj': 'unshared.obj'}, 'transform': {'position': [0, 0, 0]}, 'groups': []},
                            {'name': 'Plain2', 'class': 'CK3dObject', 'mesh': {'obj': 'unshared.obj'}, 'transform': {'position': [5, 0, 0]}, 'groups': []},
                            {'name': 'Shadow1', 'class': 'CK3dObject', 'mesh': {'obj': 'unshared.obj'}, 'transform': {'position': [10, 0, 0]}, 'groups': ['Shadow']},
                            {'name': 'Shadow2', 'class': 'CK3dObject', 'mesh': {'obj': 'unshared.obj'}, 'transform': {'position': [15, 0, 0]}, 'groups': ['Shadow']},
                            {'name': 'Collider1', 'class': 'CK3dObject', 'mesh': {'obj': 'unshared.obj'}, 'transform': {'position': [20, 0, 0]}, 'groups': ['DepthTestCubes']},
                            {'name': 'Stopper1', 'class': 'CK3dObject', 'mesh': {'obj': 'unshared.obj'}, 'transform': {'position': [22, 0, 0]}, 'groups': ['Phys_FloorStopper']},
                            {'name': 'ZeroN', 'class': 'CK3dObject', 'mesh': {'obj': 'zero_n.obj'}, 'transform': {'position': [25, 0, 0]}, 'groups': []},
                        ],
                    }
                ],
            }
            (proj / 'manifest.json').write_text(json.dumps(manifest, indent=2), encoding='utf-8')

            opt_nmo = root / 'opt.nmo'
            opt_raw = root / 'opt_raw.nmo'
            info9 = project.pack_release(proj, opt_nmo, nmo, compress=9, optimize=True, checker=None)
            info0 = project.pack_release(proj, opt_raw, nmo, compress=0, optimize=True, checker=None)
            self.assertTrue(info9['optimized'])
            self.assertTrue(info0['optimized'])
            self.assertEqual(info9['optimize_stats']['meshes_deduplicated'], 0)
            self.assertEqual(
                info9['optimize_stats']['vertices_before'], info9['optimize_stats']['vertices_after']
            )

            # compress=0 must actually leave data uncompressed (write_mode & 0x8 == 0)
            hdr0 = struct.unpack_from('<8s14I', opt_raw.read_bytes(), 0)
            self.assertEqual(hdr0[5] & 0x8, 0)
            self.assertEqual(hdr0[7], hdr0[8])

            # libnmo's CLI optimizer keeps what scripts can see: every object keeps
            # its own CKMesh, and each mesh its vertices, their order, its faces and
            # its material slots (the unused one included). It only leaves out
            # normals BuildNormals rebuilds bit for bit; a DepthTestCubes collider
            # also loses its UVs. Explicit zero normals stay stored.
            ents = {o['name']: field_values(o) for o in nmo.objects(opt_nmo, 'CK3dObject')}
            meshes = [ents[name]['current_mesh'] for name in (
                'Plain1', 'Plain2', 'Shadow1', 'Shadow2', 'Collider1', 'Stopper1', 'ZeroN')]
            self.assertEqual(len(set(meshes)), len(meshes))

            views = nmo.mesh_views(opt_nmo, include_materials=True)
            if views is not None:
                for name in ('Plain1', 'Plain2', 'Shadow1', 'Shadow2', 'Collider1', 'Stopper1'):
                    with self.subTest(object=name):
                        view = views[int(ents[name]['current_mesh'])]
                        self.assertEqual(view.vertex_count, 9)
                        self.assertEqual(list(view.unpack_indices()), list(range(9)))
                        self.assertEqual(view.material_group_count, 3)
                        self.assertEqual(view.face_materials, (1, 2, 1))
                        self.assertFalse(view.zero_normals_stored)
                        points = [tuple(row[:3]) for row in view.iter_vertices()]
                        self.assertEqual(points[:3], [(0.0, 0.0, 0.0), (1.0, 0.0, 0.0), (0.0, 1.0, 0.0)])
                        uvs = {tuple(row[6:8]) for row in view.iter_vertices()}
                        self.assertEqual(len(uvs), 1 if name == 'Collider1' else 5)

                zeron_v = views[int(ents['ZeroN']['current_mesh'])]
                self.assertTrue(zeron_v.zero_normals_stored)

            # Unpack + optimized repack is strictly idempotent via compare_nmo.
            unp = root / 'unp'
            unpack_level(opt_nmo, unp, nmo)
            rep = root / 'rep.nmo'
            project.pack_release(unp, rep, nmo, compress=9, optimize=True, checker=None)
            self.assertEqual(compare_nmo(opt_nmo, rep, nmo).diffs, [])

            # CLI validation: optimize sub-options require --optimize; invalid --compress rejected.
            import subprocess
            cli = os.environ['NMO_TEST_CLI']
            bad_conv = subprocess.run(
                [cli, 'convert', 'copy', str(opt_nmo), '-o', str(root / 'bad.nmo'), '--normal-tol', '0.001'],
                capture_output=True, text=True, check=False,
             encoding='utf-8', errors='replace')
            self.assertNotEqual(bad_conv.returncode, 0)
            self.assertIn('--optimize', bad_conv.stderr)

            bad_comp = subprocess.run(
                [cli, 'convert', 'copy', str(opt_nmo), '-o', str(root / 'bad_c.nmo'), '--compress', '99'],
                capture_output=True, text=True, check=False,
             encoding='utf-8', errors='replace')
            self.assertNotEqual(bad_comp.returncode, 0)

            bad_patch = subprocess.run(
                [cli, 'patch', 'apply', '--project', str(proj / 'manifest.json'), '-o', str(root / 'bad_p.nmo'), '--normal-tol', '0.001'],
                capture_output=True, text=True, check=False,
             encoding='utf-8', errors='replace')
            self.assertNotEqual(bad_patch.returncode, 0)
            self.assertIn('--optimize', bad_patch.stderr)

            # patch apply --project --optimize -f json emits optimize_stats; non-optimize omits it.
            plain_json = nmo.data(
                'patch', 'apply', '--project', str(proj / 'manifest.json'),
                '-o', str(root / 'plain_out.nmo'), '--compress', '9',
            )
            self.assertNotIn('optimize_stats', plain_json)

            opt_json = nmo.data(
                'patch', 'apply', '--project', str(proj / 'manifest.json'),
                '-o', str(root / 'opt_out.nmo'), '--compress', '9',
                '--optimize', '--keep-unique-groups', 'Shadow',
                '--collider-groups', 'DepthTestCubes',
            )
            ostats = opt_json['optimize_stats']
            self.assertEqual(ostats['meshes_deduplicated'], 0)
            self.assertEqual(ostats['vertices_before'], ostats['vertices_after'])
            self.assertEqual(ostats['material_groups_before'], ostats['material_groups_after'])
            self.assertEqual(
                ostats['material_switches_before'], ostats['material_switches_after']
            )
            self.assertGreater(ostats['meshes_normals_omitted'], 0)

            # convert copy --optimize emits a concise text summary line.
            conv_txt = subprocess.run(
                [cli, 'convert', 'copy', str(root / 'plain_out.nmo'), '-o', str(root / 'conv_out.nmo'), '--optimize'],
                capture_output=True, text=True, check=True,
             encoding='utf-8', errors='replace')
            self.assertIn('Optimized:', conv_txt.stdout)

    def test_compare_degenerate_cyclic_rotation_and_material_pruning(self) -> None:
        from ballance.core.obj import Mesh
        from ballance.extract.elements import write_faces
        from ballance.game.catalog import FLAMES_TEXTURE
        from ballance.route.manifest import prune_unused_floor_materials
        from ballance.verify.compare import _local_mesh_signature

        def _fake_mesh(indices: list[int]) -> dict:
            return {
                'fields': [
                    {
                        'name': 'vertices',
                        'items': [
                            {'fields': [{'name': 'position', 'value': '0 0 0'}, {'name': 'normal', 'value': '0 0 1'}, {'name': 'uv', 'value': '0 0'}]},
                            {'fields': [{'name': 'position', 'value': '1 0 0'}, {'name': 'normal', 'value': '0 0 1'}, {'name': 'uv', 'value': '1 0'}]},
                        ],
                    },
                    {'name': 'faces', 'items': [{'fields': [{'name': 'material_group_idx', 'value': '0'}]}]},
                    {'name': 'face_vertex_indices', 'items': indices},
                    {'name': 'material_groups', 'items': []},
                    {'name': 'zero_normals_stored', 'value': 'false'},
                ]
            }

        sig_aba, _ = _local_mesh_signature(_fake_mesh([0, 1, 0]), {})
        sig_baa, _ = _local_mesh_signature(_fake_mesh([1, 0, 0]), {})
        sig_aab, _ = _local_mesh_signature(_fake_mesh([0, 0, 1]), {})
        self.assertEqual(sig_aba['triangle_soup_sha256'], sig_aab['triangle_soup_sha256'])
        self.assertEqual(sig_baa['triangle_soup_sha256'], sig_aab['triangle_soup_sha256'])

        with tempfile.TemporaryDirectory(prefix='prune-mat-') as tmp:
            root = Path(tmp)
            (root / 'road.obj').write_text(
                'usemtl Floor_Top_Profile\n'
                'usemtl Floor_Top_Flat\n'
                'v 0 0 0\nv 1 0 0\nv 0 0 1\n'
                'f 1 2 3\n',
                encoding='utf-8',
            )
            doc = {
                'materials': [
                    {'name': 'Floor_Top_Flat'},
                    {'name': 'Floor_Top_Border'},
                    {'name': 'Floor_Top_Profile'},
                    {'name': 'Floor_Side'},
                    dict(FLAMES_TEXTURE),
                ],
                'scenes': [
                    {'name': 'S1', 'objects': [{'name': 'Road', 'mesh': {'obj': 'road.obj'}}]},
                    {'name': 'S2', 'objects': [{'name': 'SideRef', 'materials': {'slot0': 'Floor_Side'}}]},
                ],
            }
            prune_unused_floor_materials(doc, root)
            kept = [m['name'] for m in doc['materials']]
            self.assertEqual(kept, ['Floor_Top_Flat', 'Floor_Side', FLAMES_TEXTURE['name']])

            # Unassigned / empty-string material faces precede any usemtl line without bare `usemtl `.
            tri_a = [((0.0, 0.0, 0.0), (0.0, 0.0), (0.0, 1.0, 0.0)),
                     ((1.0, 0.0, 0.0), (1.0, 0.0), (0.0, 1.0, 0.0)),
                     ((0.0, 0.0, 1.0), (0.0, 1.0), (0.0, 1.0, 0.0))]
            tri_b = [((2.0, 0.0, 0.0), (0.0, 0.0), (0.0, 1.0, 0.0)),
                     ((3.0, 0.0, 0.0), (1.0, 0.0), (0.0, 1.0, 0.0)),
                     ((2.0, 0.0, 1.0), (0.0, 1.0), (0.0, 1.0, 0.0))]
            write_faces([('MatA', tri_a), ('', tri_b)], [], (0.0, 0.0, 0.0), 'elem', root)
            elem_lines = (root / 'elem.obj').read_text(encoding='utf-8').splitlines()
            self.assertNotIn('usemtl ', elem_lines)
            first_f = next(i for i, ln in enumerate(elem_lines) if ln.startswith('f '))
            first_usemtl = elem_lines.index('usemtl MatA')
            self.assertLess(first_f, first_usemtl)

            m = Mesh()
            m.triangle('MatA', (0, 1, 0), ((0, 0, 0), (0, 0)), ((1, 0, 0), (1, 0)), ((0, 0, 1), (0, 1)))
            m.lines.append('usemtl ')
            m.lines.append('f 1/1/1 2/2/2 3/3/3')
            m.write(root / 'mesh_unassigned.obj')
            mesh_lines = (root / 'mesh_unassigned.obj').read_text(encoding='utf-8').splitlines()
            self.assertNotIn('usemtl ', mesh_lines)
            self.assertLess(
                next(i for i, ln in enumerate(mesh_lines) if ln.startswith('f ')),
                mesh_lines.index('usemtl MatA'),
            )


if __name__ == '__main__':
    unittest.main()
