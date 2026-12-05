"""Parity and fallback tests for C17 libnmo scene BVH and software rasterizer kernels."""

from __future__ import annotations

import os
from pathlib import Path
import sys
import tempfile
import unittest
from unittest import mock

import numpy as np
from PIL import Image

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from ballance.core.nmo import Nmo
from ballance.core.nmo_native import (
    NativeSceneBvh,
    has_native_scene_query,
    has_native_scene_raster,
)
from ballance.core.obj import Triangle
from ballance.verify.camera_occlusion import CameraSample, analyze_camera_occlusion
from ballance.view.render import Camera, PerspectiveCamera, Textures, render, render_perspective
from ballance.extract.scene import SceneObject, load_level


def _quad_tris(
    x0: float,
    x1: float,
    y: float,
    z0: float,
    z1: float,
    *,
    material: str | None = 'Floor_Top',
    normals: tuple[tuple[float, float, float], ...] | None = None,
    uvs: tuple[tuple[float, float], ...] | None = None,
) -> list[Triangle]:
    p00 = (x0, y, z0)
    p10 = (x1, y, z0)
    p11 = (x1, y, z1)
    p01 = (x0, y, z1)
    n1 = (normals[0], normals[1], normals[2]) if normals is not None else None
    n2 = (normals[0], normals[2], normals[3]) if normals is not None else None
    uv1 = (uvs[0], uvs[1], uvs[2]) if uvs is not None else None
    uv2 = (uvs[0], uvs[2], uvs[3]) if uvs is not None else None
    return [
        Triangle(material, (p00, p10, p11), uv1, n1),
        Triangle(material, (p00, p11, p01), uv2, n2),
    ]


def _make_rich_scene() -> list[SceneObject]:
    floor = SceneObject(
        name='A01_Floor_Main',
        groups=['Phys_Floors', 'Shadow'],
        triangles=_quad_tris(
            -30.0,
            30.0,
            0.0,
            -10.0,
            10.0,
            material='Floor_Top',
            uvs=((0.0, 0.0), (4.0, 0.0), (4.0, 2.0), (0.0, 2.0)),
        ),
        at=(0.0, 0.0, 0.0),
    )
    # Curved-normal steel rail along +Z edge
    rail_normals = (
        (0.0, 0.7071, 0.7071),
        (0.0, 0.9239, 0.3827),
        (0.0, 0.3827, 0.9239),
        (0.0, 0.7071, -0.7071),
    )
    rail = SceneObject(
        name='A01_Rail_01',
        groups=['Phys_FloorRails'],
        triangles=_quad_tris(
            -25.0,
            25.0,
            1.2,
            6.0,
            9.0,
            material='Rail_Metal',
            normals=rail_normals,
        ),
        at=(0.0, 1.2, 7.5),
    )
    # Overhanging roof that partially occludes cameras along +X and +Z
    roof = SceneObject(
        name='A02_Roof_Overhang',
        groups=['Phys_Floors'],
        triangles=_quad_tris(-12.0, 18.0, 14.0, -8.0, 16.0, material='Floor_Side'),
        at=(3.0, 14.0, 4.0),
    )
    # Tall side wall blocking -X camera
    wall_tris = [
        Triangle(
            'Floor_Side',
            ((-16.0, 0.0, -14.0), (-16.0, 28.0, -14.0), (-16.0, 28.0, 14.0)),
            None,
            None,
        ),
        Triangle(
            'Floor_Side',
            ((-16.0, 0.0, -14.0), (-16.0, 28.0, 14.0), (-16.0, 0.0, 14.0)),
            None,
            None,
        ),
    ]
    wall = SceneObject(
        name='A02_Side_Wall',
        groups=['Phys_Floors'],
        triangles=wall_tris,
        at=(-16.0, 14.0, 0.0),
    )
    return [floor, rail, roof, wall]


class NativeSceneKernelsTest(unittest.TestCase):
    def test_disable_native_forces_python_fallback(self) -> None:
        with mock.patch.dict(os.environ, {'NMO_DISABLE_NATIVE': '1'}):
            self.assertFalse(has_native_scene_query())
            self.assertFalse(has_native_scene_raster())
            tris = np.zeros((1, 3, 3), dtype=np.float32)
            self.assertIsNone(NativeSceneBvh.create(tris))

    def test_native_bvh_direct_and_camera_occlusion_parity(self) -> None:
        if not has_native_scene_query():
            self.skipTest('libnmo shared library with nmo_scene_bvh_* not available')

        # Direct BVH API check (empty + general + parallel batch)
        empty = NativeSceneBvh.create(np.empty((0, 3, 3), dtype=np.float32))
        self.assertIsNotNone(empty)
        assert empty is not None
        with empty:
            self.assertEqual(empty.triangle_count, 0)
            t, oid = empty.cast_parallel_batch(
                np.array([[0.0, 0.0, 0.0]], dtype=np.float32), (0.0, 1.0, 0.0), 0.1, 20.0
            )
            self.assertEqual(int(oid[0]), -1)
            self.assertAlmostEqual(float(t[0]), 20.0, places=5)

        scene = _make_rich_scene()
        samples = [
            CameraSample((float(x), 0.0, float(z)), f'pt_{x}_{z}', chain_id='main', heading=(1.0, 0.0))
            for x in range(-22, 24, 3)
            for z in (-4, 0, 4)
        ]

        rep_native = analyze_camera_occlusion(scene, sample_points=samples)
        with mock.patch.dict(os.environ, {'NMO_DISABLE_NATIVE': '1'}):
            rep_python = analyze_camera_occlusion(scene, sample_points=samples)

        self.assertEqual(rep_native['status'], rep_python['status'])
        self.assertEqual(rep_native['occluder_objects'], rep_python['occluder_objects'])
        self.assertEqual(rep_native['samples_tested'], rep_python['samples_tested'])
        self.assertEqual(rep_native['occluded_samples'], rep_python['occluded_samples'])
        self.assertEqual(rep_native['blind_spots'], rep_python['blind_spots'])
        self.assertEqual(rep_native['forced_switches'], rep_python['forced_switches'])
        self.assertEqual(rep_native['lookahead_blocked_samples'], rep_python['lookahead_blocked_samples'])
        self.assertEqual(rep_native['per_direction'], rep_python['per_direction'])

    def test_ortho_rasterizer_pixel_parity_with_textures_and_rails(self) -> None:
        if not has_native_scene_raster():
            self.skipTest('libnmo shared library with nmo_scene_raster_* not available')

        scene = _make_rich_scene()
        bounds = (-35.0, 35.0, -5.0, 30.0, -20.0, 20.0)
        cam = Camera(yaw=35.0, pitch=38.0, bounds=bounds, scale=3.0)

        with tempfile.TemporaryDirectory() as tmp:
            tex_dir = Path(tmp)
            # Create a real checkerboard texture file matching Floor_Top's catalog texture name.
            textures_probe = Textures(tex_dir)
            tex_name = textures_probe.files.get('Floor_Top')
            if tex_name:
                checker = np.zeros((16, 16, 3), dtype=np.uint8)
                checker[:8, :8] = (220, 180, 120)
                checker[8:, 8:] = (220, 180, 120)
                checker[:8, 8:] = (120, 160, 210)
                checker[8:, :8] = (90, 110, 150)
                Image.fromarray(checker).save(tex_dir / tex_name)

            textures_nat = Textures(tex_dir)
            textures_py = Textures(tex_dir)

            img_native = np.asarray(render(scene, textures_nat, cam), dtype=np.int16)
            with mock.patch.dict(os.environ, {'NMO_DISABLE_NATIVE': '1'}):
                img_python = np.asarray(render(scene, textures_py, cam), dtype=np.int16)

        self.assertEqual(img_native.shape, img_python.shape)
        diff = np.abs(img_native - img_python)
        # Allow tiny float32-vs-float64 edge/specular rounding on at most 0.5% of pixels.
        close_fraction = float(np.mean(diff.max(axis=2) <= 2))
        self.assertGreater(
            close_fraction,
            0.995,
            f'ortho raster mismatch: only {close_fraction:.4f} within 2 LSB (max diff={int(diff.max())})',
        )
        self.assertLess(float(diff.mean()), 0.25)

    def test_perspective_rasterizer_pixel_parity_and_markers(self) -> None:
        if not has_native_scene_raster():
            self.skipTest('libnmo shared library with nmo_scene_raster_* not available')

        scene = _make_rich_scene()
        # Eye positioned so the roof straddles near-plane and occludes the target at (2, 1.3, 2).
        cam = PerspectiveCamera(
            eye=(24.0, 36.0, 2.0),
            target=(2.0, 1.3, 2.0),
            width=240,
            height=180,
            near=3.0,
            far=400.0,
        )
        textures = Textures(None)

        img_native = np.asarray(
            render_perspective(
                scene,
                textures,
                cam,
                target_marker=(2.0, 1.3, 2.0),
                lookahead_marker=(7.0, 1.3, 2.0),
            ),
            dtype=np.int16,
        )
        with mock.patch.dict(os.environ, {'NMO_DISABLE_NATIVE': '1'}):
            img_python = np.asarray(
                render_perspective(
                    scene,
                    textures,
                    cam,
                    target_marker=(2.0, 1.3, 2.0),
                    lookahead_marker=(7.0, 1.3, 2.0),
                ),
                dtype=np.int16,
            )

        self.assertEqual(img_native.shape, img_python.shape)
        diff = np.abs(img_native - img_python)
        close_fraction = float(np.mean(diff.max(axis=2) <= 2))
        self.assertGreater(
            close_fraction,
            0.995,
            f'perspective raster mismatch: only {close_fraction:.4f} within 2 LSB',
        )
        self.assertLess(float(diff.mean()), 0.25)

    def test_extract_scene_geometry_and_lazy_packed_scene_object(self) -> None:
        game = os.environ.get('BALLANCE_GAME_DIR', '')
        box_path = Path(game, '3D Entities', 'PH', 'P_Box.nmo')
        nmo_cli = os.environ.get('NMO_TEST_CLI')
        if not game or not box_path.is_file() or not nmo_cli or not has_native_scene_query():
            self.skipTest('P_Box.nmo fixture or native libnmo CLI unavailable')

        nmo = Nmo(nmo_cli)
        geom = nmo.extract_scene_geometry(box_path, include_hidden=True, derive_normals=True)
        self.assertIsNotNone(geom)
        assert geom is not None
        self.assertGreaterEqual(len(geom.entities), 1)
        self.assertGreater(int(geom.positions_xyz.shape[0]), 0)
        self.assertEqual(geom.positions_xyz.shape, geom.normals_xyz.shape)

        scene = load_level(box_path, nmo, hidden=True)
        self.assertEqual(len(scene), len(geom.entities))
        for obj, ent in zip(scene, geom.entities):
            self.assertIsNotNone(obj.packed)
            self.assertEqual(obj.triangle_count, ent.triangle_count)
            # Lazy materialization matches packed triangle count & bounds.
            tris = obj.triangles
            self.assertEqual(len(tris), ent.triangle_count)


if __name__ == '__main__':
    unittest.main()
