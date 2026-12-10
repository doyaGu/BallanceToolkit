"""Phase 3 tests: glTF 2.0 importer, semantic anchors, 65k/Shadow splitting,
embedded custom materials & texture release gate, and multi-layer diagnostic GLB export."""

from __future__ import annotations

import base64
import io
import json
import os
import shutil
import struct
import subprocess
import sys
import tempfile
import unittest
from contextlib import redirect_stdout
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from ballance import cli
from ballance.core import project
from ballance.extract import release
from ballance.core.gltf import (
    DiagnosticMeshSpec,
    append_meshes_to_glb,
    encode_png_rgba,
    load_gltf,
    read_glb,
    write_glb,
)
from ballance.core.nmo import Nmo
from ballance.core.obj import Mesh, read_obj
from ballance.extract.check import LevelCheckContext, Report, _rule_texture_layout, check as check_level
from ballance.game.materials import load_presets
from ballance.route import build as route_build
from ballance.route.gltf_import import import_gltf_asset, prepare_custom_materials
from ballance.route.shadow_split import mesh_has_vertical_overlap
from ballance.runtime import harness
from ballance.verify.ivp import FRAME_MS_STR
from ballance.verify.play import play as play_level
from ballance.view.diagnostic_export import (
    ALL_DIAGNOSTIC_LAYERS,
    DEFAULT_DIAGNOSTIC_LAYERS,
    export_diagnostic_glb,
)


def _make_checker_png(width: int = 8, height: int = 8, color_a=(220, 60, 40, 255), color_b=(40, 180, 220, 255)) -> bytes:
    buf = bytearray()
    for y in range(height):
        for x in range(width):
            c = color_a if (x + y) % 2 == 0 else color_b
            buf.extend(c)
    return encode_png_rgba(width, height, bytes(buf))


def _pack_mesh_primitive_into_bin(
    bin_buf: bytearray,
    buffer_views: list[dict],
    accessors: list[dict],
    positions: list[tuple[float, float, float]],
    normals: list[tuple[float, float, float]],
    uvs: list[tuple[float, float]],
    indices: list[int],
    material_index: int | None = None,
) -> dict:
    def _add_bv(data: bytes, target: int) -> int:
        if len(bin_buf) % 4:
            bin_buf.extend(b'\x00' * (4 - (len(bin_buf) % 4)))
        off = len(bin_buf)
        bin_buf.extend(data)
        idx = len(buffer_views)
        buffer_views.append({'buffer': 0, 'byteOffset': off, 'byteLength': len(data), 'target': target})
        return idx

    pos_bv = _add_bv(b''.join(struct.pack('<3f', *p) for p in positions), 34962)
    nrm_bv = _add_bv(b''.join(struct.pack('<3f', *n) for n in normals), 34962)
    uv_bv = _add_bv(b''.join(struct.pack('<2f', *u) for u in uvs), 34962)
    idx_bv = _add_bv(b''.join(struct.pack('<H', i) for i in indices), 34963)

    xs = [p[0] for p in positions]
    ys = [p[1] for p in positions]
    zs = [p[2] for p in positions]
    pos_acc = len(accessors)
    accessors.append(
        {
            'bufferView': pos_bv,
            'componentType': 5126,
            'count': len(positions),
            'type': 'VEC3',
            'min': [min(xs), min(ys), min(zs)],
            'max': [max(xs), max(ys), max(zs)],
        }
    )
    nrm_acc = len(accessors)
    accessors.append({'bufferView': nrm_bv, 'componentType': 5126, 'count': len(normals), 'type': 'VEC3'})
    uv_acc = len(accessors)
    accessors.append({'bufferView': uv_bv, 'componentType': 5126, 'count': len(uvs), 'type': 'VEC2'})
    idx_acc = len(accessors)
    accessors.append({'bufferView': idx_bv, 'componentType': 5123, 'count': len(indices), 'type': 'SCALAR'})

    prim: dict = {
        'attributes': {'POSITION': pos_acc, 'NORMAL': nrm_acc, 'TEXCOORD_0': uv_acc},
        'indices': idx_acc,
        'mode': 4,
    }
    if material_index is not None:
        prim['material'] = material_index
    return prim


def _quad_up_gltf(x0: float, x1: float, y: float, z0: float, z1: float):
    """Right-handed glTF quad facing +Y (CCW viewed from +Y)."""
    positions = [
        (x0, y, z0),
        (x0, y, z1),
        (x1, y, z1),
        (x1, y, z0),
    ]
    normals = [(0.0, 1.0, 0.0)] * 4
    uvs = [(0.0, 0.0), (0.0, 1.0), (1.0, 1.0), (1.0, 0.0)]
    indices = [0, 1, 2, 0, 2, 3]
    return positions, normals, uvs, indices


def _box_gltf(x0: float, x1: float, y0: float, y1: float, z0: float, z1: float):
    """Closed right-handed glTF box with outward normals."""
    faces = [
        ((0.0, 1.0, 0.0), [(x0, y1, z0), (x0, y1, z1), (x1, y1, z1), (x1, y1, z0)]),
        ((0.0, -1.0, 0.0), [(x0, y0, z0), (x1, y0, z0), (x1, y0, z1), (x0, y0, z1)]),
        ((1.0, 0.0, 0.0), [(x1, y0, z0), (x1, y1, z0), (x1, y1, z1), (x1, y0, z1)]),
        ((-1.0, 0.0, 0.0), [(x0, y0, z0), (x0, y0, z1), (x0, y1, z1), (x0, y1, z0)]),
        ((0.0, 0.0, 1.0), [(x0, y0, z1), (x1, y0, z1), (x1, y1, z1), (x0, y1, z1)]),
        ((0.0, 0.0, -1.0), [(x0, y0, z0), (x0, y1, z0), (x1, y1, z0), (x1, y0, z0)]),
    ]
    positions, normals, uvs, indices = [], [], [], []
    for nrm, pts in faces:
        base = len(positions)
        positions.extend(pts)
        normals.extend([nrm] * 4)
        uvs.extend([(0.0, 0.0), (1.0, 0.0), (1.0, 1.0), (0.0, 1.0)])
        indices.extend([base, base + 1, base + 2, base, base + 2, base + 3])
    return positions, normals, uvs, indices


def _build_fixture_glb(
    path: Path,
    *,
    include_stacked_shadow: bool = True,
    include_anchors: bool = True,
    png_bytes: bytes | None = None,
) -> Path:
    bin_buf = bytearray()
    buffer_views: list[dict] = []
    accessors: list[dict] = []
    meshes: list[dict] = []
    nodes: list[dict] = []
    root_nodes: list[int] = []

    tex_bytes = png_bytes if png_bytes is not None else _make_checker_png()
    img_off = len(bin_buf)
    bin_buf.extend(tex_bytes)
    img_bv = len(buffer_views)
    buffer_views.append({'buffer': 0, 'byteOffset': img_off, 'byteLength': len(tex_bytes)})

    materials = [
        {
            'name': 'CustomStoneTex',
            'pbrMetallicRoughness': {
                'baseColorFactor': [1.0, 1.0, 1.0, 1.0],
                'baseColorTexture': {'index': 0},
            },
        },
        {
            'name': 'Floor_Top_Flat',
            'pbrMetallicRoughness': {'baseColorFactor': [1.0, 1.0, 1.0, 1.0]},
        },
    ]

    # 1. Decorative custom-textured pillar/arch (unannotated mesh -> visual only, 0 anchors).
    p_box, n_box, u_box, i_box = _box_gltf(-1.5, 1.5, 0.0, 6.0, -1.5, 1.5)
    prim_arch = _pack_mesh_primitive_into_bin(bin_buf, buffer_views, accessors, p_box, n_box, u_box, i_box, 0)
    meshes.append({'name': 'ArchMesh', 'primitives': [prim_arch]})
    root_nodes.append(len(nodes))
    nodes.append({'name': 'Arch_Decorative', 'mesh': len(meshes) - 1, 'translation': [0.0, 0.0, 0.0]})

    # 2. Stacked two-deck floor with explicit COL_FLOOR_ role prefix (triggers Shadow vertical split).
    if include_stacked_shadow:
        p0, n0, u0, i0 = _quad_up_gltf(-4.0, 4.0, 0.0, -4.0, 4.0)
        p1, n1, u1, i1 = _quad_up_gltf(-4.0, 4.0, 10.0, -4.0, 4.0)
        off = len(p0)
        prim_decks = _pack_mesh_primitive_into_bin(
            bin_buf,
            buffer_views,
            accessors,
            p0 + p1,
            n0 + n1,
            u0 + u1,
            i0 + [idx + off for idx in i1],
            1,
        )
        meshes.append({'name': 'StackedDecksMesh', 'primitives': [prim_decks]})
        root_nodes.append(len(nodes))
        nodes.append({'name': 'COL_FLOOR_StackedMonument', 'mesh': len(meshes) - 1, 'translation': [12.0, 0.0, 0.0]})

    # 3. Explicit semantic anchors (prefix + extras.ballance).
    if include_anchors:
        root_nodes.append(len(nodes))
        nodes.append({'name': 'PORT_Entry', 'translation': [2.0, 1.0, -3.0]})

        # Helper dummy mesh on checkpoint anchor must NOT become world geometry unless keep_mesh=True.
        hp, hn, hu, hi = _box_gltf(-0.5, 0.5, 0.0, 1.0, -0.5, 0.5)
        prim_helper = _pack_mesh_primitive_into_bin(bin_buf, buffer_views, accessors, hp, hn, hu, hi, 1)
        meshes.append({'name': 'AnchorHelperCube', 'primitives': [prim_helper]})
        root_nodes.append(len(nodes))
        nodes.append({'name': 'PC_TwoFlames_01', 'mesh': len(meshes) - 1, 'translation': [5.0, 0.0, 4.0]})

        root_nodes.append(len(nodes))
        nodes.append({'name': 'ELEM_TrafoPaper', 'translation': [8.0, 0.0, 0.0]})

        # Explicit extras.ballance anchor that opts into keeping its mesh.
        kp, kn, ku, ki = _quad_up_gltf(-1.0, 1.0, 2.0, -1.0, 1.0)
        prim_keep = _pack_mesh_primitive_into_bin(bin_buf, buffer_views, accessors, kp, kn, ku, ki, 0)
        meshes.append({'name': 'KeepMesh', 'primitives': [prim_keep]})
        root_nodes.append(len(nodes))
        nodes.append(
            {
                'name': 'CustomBeacon',
                'mesh': len(meshes) - 1,
                'translation': [-4.0, 0.0, 2.0],
                'extras': {'ballance': {'anchor': 'anchor', 'tag': 'vista', 'keep_mesh': True}},
            }
        )

    doc = {
        'asset': {'version': '2.0', 'generator': 'ballance-phase3-test'},
        'scene': 0,
        'scenes': [{'nodes': root_nodes}],
        'nodes': nodes,
        'meshes': meshes,
        'materials': materials,
        'textures': [{'source': 0}],
        'images': [{'name': 'CustomStoneImg', 'mimeType': 'image/png', 'bufferView': img_bv}],
        'accessors': accessors,
        'bufferViews': buffer_views,
        'buffers': [{'byteLength': len(bin_buf)}],
    }
    write_glb(path, doc, bytes(bin_buf))
    return path


def _minimal_two_checkpoint_route(extra: dict | None = None) -> dict:
    route = {
        'schema_version': 1,
        'start': {'x': 0, 'z': 0, 'heading': '+x'},
        'sectors': [
            [{'road': 20}],
            [{'road': 20}],
            [{'road': 20}],
        ],
    }
    if extra:
        route.update(extra)
    return route


class Phase3UnitTests(unittest.TestCase):
    def test_gltf_core_glb_and_gltf_roundtrip_transforms_and_winding(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            glb_path = root / 'sample.glb'
            png = _make_checker_png(4, 4)

            bin_buf = bytearray()
            bvs: list[dict] = []
            accs: list[dict] = []
            p, n, u, idx = _quad_up_gltf(0.0, 2.0, 0.0, 0.0, 2.0)
            prim = _pack_mesh_primitive_into_bin(bin_buf, bvs, accs, p, n, u, idx, 0)
            img_off = len(bin_buf)
            bin_buf.extend(png)
            img_bv = len(bvs)
            bvs.append({'buffer': 0, 'byteOffset': img_off, 'byteLength': len(png)})

            doc = {
                'asset': {'version': '2.0'},
                'scene': 0,
                'scenes': [{'nodes': [0, 2]}],
                'nodes': [
                    {'name': 'Parent', 'translation': [10.0, 2.0, 5.0], 'children': [1]},
                    {'name': 'ChildQuad', 'mesh': 0, 'translation': [1.0, 0.0, -2.0]},
                    {'name': 'MirroredQuad', 'mesh': 0, 'scale': [-1.0, 1.0, 1.0]},
                ],
                'meshes': [{'name': 'Quad', 'primitives': [prim]}],
                'materials': [
                    {
                        'name': 'MatA',
                        'pbrMetallicRoughness': {'baseColorTexture': {'index': 0}},
                    }
                ],
                'textures': [{'source': 0}],
                'images': [{'name': 'ImgA', 'mimeType': 'image/png', 'bufferView': img_bv}],
                'accessors': accs,
                'bufferViews': bvs,
                'buffers': [{'byteLength': len(bin_buf)}],
            }
            write_glb(glb_path, doc, bytes(bin_buf))

            scene = load_gltf(glb_path)
            self.assertEqual(len(scene.images), 1)
            self.assertEqual(scene.images[0].data, png)
            by_name = {node.name: node for node in scene.nodes}
            child = by_name['ChildQuad']
            # glTF world pos = (11, 2, 3) -> Virtools Z-flipped = (11, 2, -3).
            self.assertAlmostEqual(child.world_pos_vt[0], 11.0, places=5)
            self.assertAlmostEqual(child.world_pos_vt[1], 2.0, places=5)
            self.assertAlmostEqual(child.world_pos_vt[2], -3.0, places=5)
            # Check triangle winding produces +Y geometric normal (b - a) x (c - a).
            cprim = child.primitives[0]
            a, b, c = cprim.positions[cprim.indices[0]], cprim.positions[cprim.indices[1]], cprim.positions[cprim.indices[2]]
            ux, uy, uz = b[0] - a[0], b[1] - a[1], b[2] - a[2]
            vx, vy, vz = c[0] - a[0], c[1] - a[1], c[2] - a[2]
            ny = uz * vx - ux * vz
            self.assertGreater(ny, 0.0)

            # Negative-scale mirror flips determinant so winding still faces +Y.
            mirrored = by_name['MirroredQuad']
            mprim = mirrored.primitives[0]
            ma, mb, mc = mprim.positions[mprim.indices[0]], mprim.positions[mprim.indices[1]], mprim.positions[mprim.indices[2]]
            m_ny = (mb[2] - ma[2]) * (mc[0] - ma[0]) - (mb[0] - ma[0]) * (mc[2] - ma[2])
            self.assertGreater(m_ny, 0.0)

            # Also verify .gltf with external .bin + data URI image.
            gltf_path = root / 'sample.gltf'
            (root / 'sample.bin').write_bytes(bytes(bin_buf))
            doc_ext = json.loads(json.dumps(doc))
            doc_ext['buffers'] = [{'uri': 'sample.bin', 'byteLength': len(bin_buf)}]
            doc_ext['images'] = [
                {'name': 'ImgData', 'uri': 'data:image/png;base64,' + base64.b64encode(png).decode('ascii')}
            ]
            gltf_path.write_text(json.dumps(doc_ext), encoding='utf-8')
            scene_ext = load_gltf(gltf_path)
            self.assertEqual(scene_ext.images[0].data, png)
            self.assertEqual(len(scene_ext.nodes), 3)

            # Verify append_meshes_to_glb preserves base nodes and appends diagnostic node.
            out_glb = root / 'appended.glb'
            meta = append_meshes_to_glb(
                glb_path,
                [
                    DiagnosticMeshSpec(
                        node_name='DIAG_TestLayer',
                        material_name='DIAG_TestLayer_Mat',
                        color=(1.0, 0.2, 0.2, 0.5),
                        positions=[(0.0, 0.0, 0.0), (1.0, 0.0, 0.0), (1.0, 0.0, 1.0)],
                        normals=[(0.0, 1.0, 0.0)] * 3,
                        indices=[0, 1, 2],
                    )
                ],
                out_glb,
            )
            self.assertEqual(meta['appended_nodes'], ['DIAG_TestLayer'])
            out_doc, _ = read_glb(out_glb)
            node_names = [nd['name'] for nd in out_doc['nodes']]
            self.assertIn('ChildQuad', node_names)
            self.assertIn('DIAG_TestLayer', node_names)

    def test_gltf_import_explicit_anchors_only_never_infers_from_plain_meshes(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            glb = _build_fixture_glb(root / 'monument.glb', include_stacked_shadow=False, include_anchors=True)
            out = root / 'out'
            out.mkdir()
            valid_mats = {m['name'] for m in load_presets()}
            used: set[str] = set()
            res = import_gltf_asset(
                glb,
                out,
                name='Monument',
                valid_materials=valid_mats,
                used_files=used,
                position=(10.0, 0.0, 20.0),
                turn=0.0,
                scale=1.0,
            )
            # Only explicit anchor nodes produce anchors (never Arch_Decorative!).
            anchor_nodes = {a['node']: a for a in res.anchors}
            self.assertEqual(
                set(anchor_nodes.keys()),
                {'PORT_Entry', 'PC_TwoFlames_01', 'ELEM_TrafoPaper', 'CustomBeacon'},
            )
            self.assertEqual(anchor_nodes['PORT_Entry']['kind'], 'port')
            self.assertEqual(anchor_nodes['PC_TwoFlames_01']['kind'], 'checkpoint')
            self.assertEqual(anchor_nodes['ELEM_TrafoPaper']['kind'], 'element')
            self.assertEqual(anchor_nodes['CustomBeacon']['kind'], 'anchor')
            self.assertEqual(anchor_nodes['CustomBeacon']['meta'], {'tag': 'vista'})
            # PORT_Entry glTF (2, 1, -3) -> Virtools (2, 1, +3) + prop offset (10, 0, 20) = (12, 1, 23).
            self.assertEqual(anchor_nodes['PORT_Entry']['position'], [12.0, 1.0, 23.0])

            # Unannotated Arch_Decorative defaults to visual-only (no physics groups, no Shadow).
            self.assertEqual(len(res.chunks), 1)
            self.assertEqual(res.chunks[0].groups, [])
            # Arch_Decorative (12 tris) + CustomBeacon keep_mesh=True (2 tris) = 14 tris;
            # PC_TwoFlames_01 helper cube (12 tris) must be skipped!
            self.assertEqual(res.chunks[0].triangles, 14)

            # Custom embedded texture staged cleanly with bare filename and texture_save="embedded".
            self.assertEqual(len(res.custom_materials), 1)
            cmat = res.custom_materials[0]
            self.assertEqual(cmat['texture_save'], 'embedded')
            self.assertNotIn('/', cmat['texture'])
            self.assertNotIn('\\', cmat['texture'])
            self.assertTrue((out / cmat['texture']).is_file())

    def test_gltf_import_automatic_65k_chunking_and_shadow_vertical_partitioning(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            out = root / 'out'
            out.mkdir()

            # 1. Vertex-limit chunking test (small max_vertices simulating CKMesh 65,535 cap).
            bin_buf = bytearray()
            bvs: list[dict] = []
            accs: list[dict] = []
            pos, nrm, uv, idx = [], [], [], []
            for k in range(20):
                qp, qn, qu, qi = _quad_up_gltf(k * 3.0, k * 3.0 + 2.0, 0.0, 0.0, 2.0)
                base = len(pos)
                pos.extend(qp)
                nrm.extend(qn)
                uv.extend(qu)
                idx.extend(i + base for i in qi)
            prim = _pack_mesh_primitive_into_bin(bin_buf, bvs, accs, pos, nrm, uv, idx, 0)
            dense_glb = root / 'dense.glb'
            write_glb(
                dense_glb,
                {
                    'asset': {'version': '2.0'},
                    'scene': 0,
                    'scenes': [{'nodes': [0]}],
                    'nodes': [{'name': 'DenseStrip', 'mesh': 0}],
                    'meshes': [{'name': 'DenseMesh', 'primitives': [prim]}],
                    'materials': [{'name': 'Floor_Top_Flat'}],
                    'accessors': accs,
                    'bufferViews': bvs,
                    'buffers': [{'byteLength': len(bin_buf)}],
                },
                bytes(bin_buf),
            )
            res_chunked = import_gltf_asset(
                dense_glb,
                out,
                name='Dense',
                valid_materials={'Floor_Top_Flat'},
                used_files=set(),
                max_vertices=24,
            )
            self.assertGreater(len(res_chunked.chunks), 1)
            self.assertEqual(sum(c.triangles for c in res_chunked.chunks), 40)
            for chunk in res_chunked.chunks:
                self.assertLessEqual(chunk.vertices, 24)

            # 2. Stacked two-deck Shadow partitioning + exclusive CKMesh guarantee.
            stacked_glb = _build_fixture_glb(root / 'stacked.glb', include_stacked_shadow=True, include_anchors=False)
            out_s = root / 'out_shadow'
            out_s.mkdir()
            valid_mats = {m['name'] for m in load_presets()}
            res_shadow = import_gltf_asset(
                stacked_glb,
                out_s,
                name='Stacked',
                valid_materials=valid_mats,
                used_files=set(),
                position=(30.0, 0.0, 30.0),
            )
            shadow_chunks = [c for c in res_shadow.chunks if 'Shadow' in c.groups]
            self.assertGreaterEqual(len(shadow_chunks), 2)
            # Every emitted Shadow chunk must be overlap-free and have a unique OBJ file.
            self.assertEqual(len({c.obj for c in shadow_chunks}), len(shadow_chunks))
            for chunk in shadow_chunks:
                tris = read_obj(out_s / chunk.obj)
                probe = Mesh()
                for tri in tris:
                    probe.triangle(
                        tri.material or 'Floor_Top_Flat',
                        (0.0, 1.0, 0.0),
                        (tri.points[0], (0.0, 0.0)),
                        (tri.points[1], (1.0, 0.0)),
                        (tri.points[2], (1.0, 1.0)),
                    )
                self.assertFalse(mesh_has_vertical_overlap(probe))

    def test_custom_materials_validation_and_embedded_staging(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            out = root / 'out'
            out.mkdir()
            tex_dir = root / 'textures'
            tex_dir.mkdir()
            (tex_dir / 'hero_tile.png').write_bytes(_make_checker_png(8, 8))
            presets = load_presets()

            staged, valid = prepare_custom_materials(
                [
                    {'name': 'HeroTile', 'texture': 'textures/hero_tile.png'},
                    {'name': 'RetailFloorAlias', 'texture': 'Floor_Top_Flat.bmp', 'texture_save': 'external'},
                ],
                out,
                presets,
                route_dir=root,
            )
            self.assertIn('HeroTile', valid)
            self.assertEqual(staged[0]['texture_save'], 'embedded')
            self.assertEqual(staged[0]['texture_format'], 'argb8888')
            self.assertNotIn('/', staged[0]['texture'])
            self.assertTrue((out / staged[0]['texture']).is_file())
            self.assertEqual(staged[1]['texture_save'], 'external')

            # Reject non-retail external texture.
            with self.assertRaisesRegex(ValueError, 'not in retail Ballance'):
                prepare_custom_materials(
                    [{'name': 'BadExt', 'texture': 'custom_missing.png', 'texture_save': 'external'}],
                    out,
                    presets,
                    route_dir=root,
                )

            # Reject author-machine path leak on external texture.
            for bad_path in ('/Users/dev/Floor_Top_Flat.bmp', r'C:\Ballance\Floor_Top_Flat.bmp'):
                with self.assertRaisesRegex(ValueError, 'bare retail filename'):
                    prepare_custom_materials(
                        [{'name': 'LeakExt', 'texture': bad_path, 'texture_save': 'external'}],
                        out,
                        presets,
                        route_dir=root,
                    )

            # Verify project.inputs tracks embedded texture files cleanly.
            route = _minimal_two_checkpoint_route(
                {
                    'materials': [{'name': 'HeroTile', 'texture': 'textures/hero_tile.png'}],
                    'props': [
                        {
                            'name': 'HeroBox',
                            'parts': [{'box': {'center': [0, 1, 0], 'half': [1, 1, 1], 'material': 'HeroTile'}}],
                            'position': [0.0, 0.0, 25.0],
                        }
                    ],
                }
            )
            proj_dir = root / 'proj'
            route_path = root / 'route.json'
            route_path.write_text(json.dumps(route), encoding='utf-8')
            rc = route_build.build(route_path, proj_dir, None, 'HeroTest')
            self.assertEqual(rc, 0)
            tracked = project.inputs(proj_dir)
            embedded_tex = [f for f in tracked if f.startswith('Tex_hero_tile_') and f.endswith('.png')]
            self.assertEqual(len(embedded_tex), 1)
            self.assertEqual(project.inspect(proj_dir)['status'], 'passed')

    def test_extract_check_texture_release_gate_rules(self) -> None:
        class _FakeNmo:
            def __init__(self, textures: list[dict]) -> None:
                self._textures = textures

            def data(self, *args):
                return {'objects': self._textures}

        def _make_tex(
            name: str,
            *,
            save_options: str,
            bitmap_kind: int,
            slots: list[str] | None = None,
            reader_w: int = 0,
            reader_h: int = 0,
            movie: str = '""',
            has_movie: bool = False,
        ) -> dict:
            fields: list[dict] = [
                {'name': 'has_desired_video_format', 'value': False},
                {'name': 'has_transparent_color', 'value': True},
                {'name': 'uses_texonly_identifier', 'value': False},
                {'name': 'save_options', 'value': save_options},
                {'name': 'bitmap_kind', 'value': bitmap_kind},
                {'name': 'reader_width', 'value': reader_w},
                {'name': 'reader_height', 'value': reader_h},
                {'name': 'has_movie_filename', 'value': has_movie},
                {'name': 'movie_filename', 'value': movie},
            ]
            if slots is not None:
                fields.append({'name': 'slot_filenames', 'items': slots})
            return {'name': name, 'fields': fields}

        def _run_rule(textures: list[dict]) -> list[tuple[str, str]]:
            rep = Report()
            ctx = LevelCheckContext(
                level=Path('dummy.nmo'),
                nmo=_FakeNmo(textures),  # type: ignore[arg-type]
                report=rep,
                file_version=8,
                names_by_class={'CKTexture': [t['name'] for t in textures]},
                groups={},
                entities_by_id={},
                name_to_ids={},
                mesh_list=[],
                mesh_vertices={},
            )
            _rule_texture_layout(ctx)
            return [(item['severity'], item['code']) for item in rep.items]

        # Valid: retail external + valid embedded custom.
        ok = _run_rule(
            [
                _make_tex('Floor_Top_Flat', save_options='CKTEXTURE_USEGLOBAL', bitmap_kind=0, slots=['"Floor_Top_Flat.bmp"']),
                _make_tex('CustomTex', save_options='CKTEXTURE_IMAGEFORMAT', bitmap_kind=1, slots=[], reader_w=16, reader_h=16),
            ]
        )
        self.assertEqual(ok, [])

        # Author path leaks (POSIX & Windows).
        leaks = _run_rule(
            [
                _make_tex('PosixLeak', save_options='CKTEXTURE_EXTERNAL', bitmap_kind=0, slots=['"/Users/dev/custom.png"']),
                _make_tex('WinLeak', save_options='CKTEXTURE_EXTERNAL', bitmap_kind=0, slots=[r'"C:\Ballance\custom.bmp"']),
            ]
        )
        self.assertEqual(leaks, [('error', 'texture_author_path_leak')])

        # Non-retail external texture rejected.
        non_retail = _run_rule(
            [
                _make_tex('CustomExt', save_options='CKTEXTURE_EXTERNAL', bitmap_kind=0, slots=['"my_custom_wall.png"']),
                _make_tex('GlobalExt', save_options='CKTEXTURE_USEGLOBAL', bitmap_kind=0, slots=['"unpacked_tile.bmp"']),
            ]
        )
        self.assertEqual(non_retail, [('error', 'texture_non_retail_external')])

        # Empty embedded texture rejected.
        empty_emb = _run_rule(
            [
                _make_tex('EmptyEmb', save_options='CKTEXTURE_IMAGEFORMAT', bitmap_kind=0, slots=[]),
                _make_tex('ZeroDimEmb', save_options='CKTEXTURE_IMAGEFORMAT', bitmap_kind=1, slots=[], reader_w=0, reader_h=0),
            ]
        )
        self.assertEqual(empty_emb, [('error', 'texture_empty_embedded')])

    def test_diagnostic_export_trace_hard_invariant_and_cli_catalog(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            glb_src = _build_fixture_glb(root / 'decor.glb', include_stacked_shadow=False, include_anchors=True)
            route = _minimal_two_checkpoint_route(
                {
                    'props': [
                        {
                            'name': 'Decor',
                            'gltf': 'decor.glb',
                            'position': [0.0, 0.0, 25.0],
                        }
                    ]
                }
            )
            route_path = root / 'route.json'
            route_path.write_text(json.dumps(route), encoding='utf-8')
            proj = root / 'proj'
            self.assertEqual(route_build.build(route_path, proj, None, 'DiagTest'), 0)

            # Place a steer.csv directly inside the project directory!
            # The exporter MUST NOT auto-load or emit DIAG_Trace unless --trace is explicitly passed.
            steer_csv = proj / 'steer.csv'
            steer_csv.write_text(
                'frame,x,y,z,next\n'
                '0,0.0,1.0,0.0,0\n'
                '1,5.0,1.0,0.0,0\n'
                '2,10.0,1.0,0.0,1\n'
                '3,15.0,1.0,2.0,1\n',
                encoding='utf-8',
            )

            class _MockExportNmo:
                def run(self, *args: str) -> str:
                    if args[:2] == ('patch', 'apply'):
                        out_idx = args.index('-o') + 1
                        Path(args[out_idx]).write_bytes(b'Nemo')
                    elif args[:2] == ('scene', 'export'):
                        out_idx = args.index('-o') + 1
                        write_glb(
                            Path(args[out_idx]),
                            {
                                'asset': {'version': '2.0'},
                                'scene': 0,
                                'scenes': [{'nodes': [0]}],
                                'nodes': [{'name': 'A01_Floor_02'}],
                            },
                            b'',
                        )
                    return ''

            mock_nmo = _MockExportNmo()

            # 1. Default export (NO --trace): ZERO trace nodes/meshes/materials!
            out_default = root / 'diag_default.glb'
            res_default = export_diagnostic_glb(proj, out_default, mock_nmo)  # type: ignore[arg-type]
            self.assertFalse(res_default['trace_included'])
            self.assertNotIn('trace', res_default['layers_emitted'])
            self.assertIn('death_zones', res_default['layers_emitted'])
            self.assertIn('markers', res_default['layers_emitted'])
            self.assertIn('anchors', res_default['layers_emitted'])
            self.assertIn('shadow_chunks', res_default['layers_emitted'])
            doc_default, _ = read_glb(out_default)
            names_default = [n['name'] for n in doc_default['nodes']]
            self.assertIn('A01_Floor_02', names_default)
            self.assertIn('DIAG_DeathZones', names_default)
            self.assertIn('DIAG_Markers', names_default)
            self.assertIn('DIAG_Anchors', names_default)
            self.assertIn('DIAG_ShadowChunks', names_default)
            self.assertFalse(any('trace' in n.lower() for n in names_default))
            self.assertFalse(any('trace' in m.get('name', '').lower() for m in doc_default.get('meshes', [])))

            # 2. Even if 'trace' is explicitly listed in layers WITHOUT trace=path -> STILL ZERO DIAG_Trace!
            out_no_path = root / 'diag_no_path.glb'
            res_no_path = export_diagnostic_glb(
                proj, out_no_path, mock_nmo, layers=['death_zones', 'trace'], trace=None  # type: ignore[arg-type]
            )
            self.assertFalse(res_no_path['trace_included'])
            doc_no_path, _ = read_glb(out_no_path)
            self.assertFalse(any('trace' in n['name'].lower() for n in doc_no_path['nodes']))

            # 3. Passing trace=steer_csv emits DIAG_Trace cleanly!
            out_trace = root / 'diag_trace.glb'
            res_trace = export_diagnostic_glb(
                proj, out_trace, mock_nmo, trace=steer_csv  # type: ignore[arg-type]
            )
            self.assertTrue(res_trace['trace_included'])
            self.assertIn('DIAG_Trace', res_trace['appended_nodes'])
            doc_trace, _ = read_glb(out_trace)
            self.assertIn('DIAG_Trace', [n['name'] for n in doc_trace['nodes']])

            # 4. CLI catalog exposes declarative gltf spec cleanly.
            buf = io.StringIO()
            with redirect_stdout(buf):
                rc = cli.main(['catalog', 'gltf', '--json'])
            self.assertEqual(rc, 0)
            cat = json.loads(buf.getvalue())['gltf']
            self.assertEqual(tuple(cat['default_diagnostic_layers']), DEFAULT_DIAGNOSTIC_LAYERS)
            self.assertEqual(set(cat['registered_layer_builders']), set(ALL_DIAGNOSTIC_LAYERS))
            self.assertNotIn('trace', cat['default_diagnostic_layers'])


def _live_env() -> tuple[str, Path, Path] | None:
    nmo = os.environ.get('NMO_TEST_CLI') or os.environ.get('NMO')
    elements = os.environ.get('BALLANCE_ELEMENTS_DIR')
    game = os.environ.get('BALLANCE_GAME_DIR') or os.environ.get('BALLANCE')
    if not (nmo and elements and game):
        return None
    nmo_p, elem_p, game_p = Path(nmo), Path(elements), Path(game)
    if not (nmo_p.is_file() and elem_p.is_dir() and game_p.is_dir()):
        return None
    return (str(nmo_p), elem_p, game_p)


class Phase3LiveEndToEndTests(unittest.TestCase):
    def test_live_e2e_glb_embedded_texture_clean_game_dir_and_diagnostic_export(self) -> None:
        env = _live_env()
        if env is None:
            self.skipTest('live IVP environment (NMO/BALLANCE_ELEMENTS_DIR/BALLANCE_GAME_DIR) not set')
        nmo_bin, elements_dir, retail_game_dir = env
        nmo = Nmo(nmo_bin)

        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            # 1. Author a GLB with embedded custom PNG texture + stacked Shadow floors + semantic anchors,
            #    plus a second custom embedded material declared directly in route.json.
            glb_path = _build_fixture_glb(
                root / 'cathedral_arch.glb',
                include_stacked_shadow=True,
                include_anchors=True,
                png_bytes=_make_checker_png(16, 16, (210, 75, 35, 255), (30, 140, 210, 255)),
            )
            custom_banner_png = root / 'banner_custom.png'
            custom_banner_png.write_bytes(_make_checker_png(16, 16, (40, 200, 90, 255), (240, 220, 60, 255)))

            route = _minimal_two_checkpoint_route(
                {
                    'materials': [
                        {
                            'name': 'CustomBannerMat',
                            'texture': 'banner_custom.png',
                            'texture_save': 'embedded',
                            'texture_format': 'argb8888',
                            'diffuse': [1.0, 1.0, 1.0, 1.0],
                        }
                    ],
                    'props': [
                        {
                            'name': 'CathedralArch',
                            'gltf': 'cathedral_arch.glb',
                            'position': [25.0, 0.0, 35.0],
                            'clearance': 'allow',
                        },
                        {
                            'name': 'BannerPlinth',
                            'parts': [{'box': {'center': [0, 2, 0], 'half': [1.25, 2.0, 1.25], 'material': 'CustomBannerMat'}}],
                            'position': [10.0, 0.0, -25.0],
                        },
                    ],
                }
            )
            route_path = root / 'phase3_route.json'
            route_path.write_text(json.dumps(route, indent=2), encoding='utf-8')
            proj_dir = root / 'phase3_project'

            rc = route_build.build(route_path, proj_dir, elements_dir, 'Phase3Gate', game=retail_game_dir, nmo=nmo)
            self.assertEqual(rc, 0)
            self.assertTrue((proj_dir / 'gltf_anchors.json').is_file())
            self.assertEqual(project.inspect(proj_dir)['status'], 'passed')

            # 2. Pack compressed release .nmo (validates with `nmo validate all` + `extract.check`).
            release_nmo = root / 'Phase3Gate_Release.NMO'
            pack_res = release.pack_release(
                proj_dir,
                release_nmo,
                nmo,
                compress=9,
                check=True,
                block_codes=('shadow_vertical_overlap', 'shadow_aabb_bleed'),
            )
            self.assertEqual(pack_res['errors'], 0)
            self.assertTrue(release_nmo.is_file())

            # 3. Verify release artifact invariants (header v8 compressed, 2 checkpoints,
            #    0 shared Shadow meshes, 0 behaviors, embedded custom textures with pixel payload).
            ver_info = nmo.data('convert', 'version', str(release_nmo))
            self.assertEqual(ver_info['file_version'], 8)
            self.assertEqual(int(ver_info['ck_version']), 0x13022002)
            raw_hdr = release_nmo.read_bytes()[:32]
            self.assertEqual(raw_hdr[:8], b'Nemo Fi\x00')
            hdr_ck_ver, hdr_file_ver, _hdr_file_ver2, hdr_write_mode = struct.unpack_from('<IIII', raw_hdr, 12)
            self.assertEqual(hdr_ck_ver, 0x13022002)
            self.assertEqual(hdr_file_ver, 8)
            self.assertTrue(
                hdr_write_mode & 0x09,
                f'expected compressed header mode (CKFILE_WHOLECOMPRESSED=0x8), got {hdr_write_mode:#x}',
            )

            report = check_level(release_nmo, nmo)
            self.assertEqual(report.count('error'), 0, f'check errors: {report.items}')
            shadow_warns = [
                i for i in report.items if i['code'] in ('shadow_vertical_overlap', 'shadow_aabb_bleed')
            ]
            self.assertEqual(shadow_warns, [], f'shadow warnings: {shadow_warns}')

            groups = nmo.groups(release_nmo)
            self.assertEqual(
                sorted(m['name'] for m in groups.get('PC_Checkpoints', [])),
                ['PC_TwoFlames_01', 'PC_TwoFlames_02'],
            )
            # Zero shared CKMesh among Shadow group objects.
            objs_by_id = {
                o['id']: {f['name']: f.get('value') for f in o['fields']}
                for o in nmo.objects(release_nmo, 'CK3dObject')
            }
            shadow_mesh_ids = [
                objs_by_id[m['id']]['current_mesh']
                for m in groups.get('Shadow', [])
                if m.get('id') in objs_by_id
            ]
            self.assertEqual(len(shadow_mesh_ids), len(set(shadow_mesh_ids)))

            # Verify zero CKBehavior scripts (pure stock-BB vanilla level file).
            all_objects = nmo.data('object', 'list', str(release_nmo))['objects']
            self.assertFalse(any(o['class_name'] == 'CKBehavior' for o in all_objects))

            # Verify BOTH custom textures are embedded with non-zero bitmap payload and 0 path leaks.
            textures = nmo.objects(release_nmo, 'CKTexture')
            embedded_texs = []
            for tex in textures:
                tf = {f['name']: f.get('value') for f in tex['fields']}
                if int(tf.get('bitmap_kind') or 0) > 0:
                    embedded_texs.append((tex['name'], tf))
            self.assertGreaterEqual(len(embedded_texs), 2)
            for tname, tf in embedded_texs:
                self.assertEqual(int(tf['reader_width']), 16, tname)
                self.assertEqual(int(tf['reader_height']), 16, tname)
                self.assertFalse(tf['has_slot_filenames'], tname)

            # 4. Clean game directory live IVP run:
            #    (a) Mirror ONLY retail Ballance directories (zero custom textures on disk!).
            clean_game = root / 'clean_game'
            clean_game.mkdir()
            for child in retail_game_dir.iterdir():
                (clean_game / child.name).symlink_to(child)
            self.assertFalse((clean_game / 'Textures' / 'banner_custom.png').exists())

            #    (b) Copy ONLY the single compressed release .nmo into an otherwise EMPTY write
            #        folder (zero custom PNGs, zero OBJs, zero manifest on disk!) and boot it in
            #        headless IVP to prove single-file self-contained texture loading.
            isolated_write = root / 'isolated_single_file'
            isolated_write.mkdir()
            shutil.copyfile(release_nmo, isolated_write / 'Level_01.NMO')
            self.assertEqual([p.name for p in isolated_write.iterdir()], ['Level_01.NMO'])
            base_cmo = harness.ensure(nmo)
            boot_proc = subprocess.run(
                [
                    nmo.executable,
                    'behavior',
                    'run',
                    '--physics',
                    'ivp',
                    '--delta',
                    FRAME_MS_STR,
                    '--seed',
                    '1',
                    '--write',
                    str(isolated_write),
                    '--path',
                    str(clean_game),
                    '-n',
                    '450',
                    str(base_cmo),
                ],
                cwd=clean_game,
                capture_output=True,
                text=True,
                timeout=120,
                check=False,
             encoding='utf-8', errors='replace')
            self.assertEqual(boot_proc.returncode, 0, boot_proc.stderr or boot_proc.stdout[-800:])
            boot_out = (boot_proc.stdout + '\n' + boot_proc.stderr).lower()
            self.assertNotIn('banner_custom.png', boot_out)
            self.assertNotIn('missing texture', boot_out)
            self.assertNotIn('failed to load texture', boot_out)

            #    (c) Full guided IVP playthrough across both checkpoints to finish in clean_game.
            play_res = play_level(proj_dir, 4200, nmo, clean_game, sector=1)
            cp_events = [f for f, ev in play_res.events if ev == 'Checkpoint reached']
            self.assertGreaterEqual(len(cp_events), 2, f'events={play_res.events}')
            self.assertIsNotNone(play_res.finished, f'level did not finish: events={play_res.events}')
            self.assertEqual(play_res.falls, [], f'unexpected falls: {play_res.falls}')
            run_log = (proj_dir / 'run.log').read_text(encoding='utf-8', errors='replace')
            self.assertNotIn('banner_custom.png', run_log)
            self.assertNotIn('missing texture', run_log.lower())

            # 5. Live multi-layer diagnostic GLB export via real `nmo scene export` & CLI:
            #    (a) WITHOUT --trace (even though steer.csv now exists in proj_dir!) -> 0 DIAG_Trace!
            diag_no_trace = root / 'live_diag_no_trace.glb'
            buf1 = io.StringIO()
            with redirect_stdout(buf1):
                rc1 = cli.main(
                    ['export-scene', str(proj_dir), '-o', str(diag_no_trace), '--nmo', nmo_bin, '--json']
                )
            self.assertEqual(rc1, 0)
            info1 = json.loads(buf1.getvalue())
            self.assertFalse(info1['trace_included'])
            self.assertNotIn('DIAG_Trace', info1['appended_nodes'])
            doc1, _ = read_glb(diag_no_trace)
            node_names_1 = [n['name'] for n in doc1['nodes']]
            self.assertIn('DIAG_DeathZones', node_names_1)
            self.assertIn('DIAG_Markers', node_names_1)
            self.assertIn('DIAG_Anchors', node_names_1)
            self.assertIn('DIAG_ShadowChunks', node_names_1)
            self.assertFalse(any('trace' in n.lower() for n in node_names_1))
            # Verify `nmo scene export` preserved embedded PNG textures as GLB bufferViews!
            embedded_glb_images = [img for img in doc1.get('images', []) if 'bufferView' in img]
            self.assertGreaterEqual(len(embedded_glb_images), 2)

            #    (b) WITH --trace <steer.csv> -> DIAG_Trace emitted cleanly!
            diag_with_trace = root / 'live_diag_with_trace.glb'
            buf2 = io.StringIO()
            with redirect_stdout(buf2):
                rc2 = cli.main(
                    [
                        'export-scene',
                        str(proj_dir),
                        '-o',
                        str(diag_with_trace),
                        '--trace',
                        str(proj_dir / 'steer.csv'),
                        '--nmo',
                        nmo_bin,
                        '--json',
                    ]
                )
            self.assertEqual(rc2, 0)
            info2 = json.loads(buf2.getvalue())
            self.assertTrue(info2['trace_included'])
            self.assertIn('DIAG_Trace', info2['appended_nodes'])
            doc2, _ = read_glb(diag_with_trace)
            self.assertIn('DIAG_Trace', [n['name'] for n in doc2['nodes']])
            # Confirm exported diagnostic GLB parses cleanly through load_gltf too!
            parsed_diag = load_gltf(diag_with_trace)
            diag_trace_nodes = [n for n in parsed_diag.nodes if n.name == 'DIAG_Trace']
            self.assertEqual(len(diag_trace_nodes), 1)
            self.assertGreater(len(diag_trace_nodes[0].primitives[0].indices), 0)


if __name__ == '__main__':
    unittest.main()
