"""Procedural floor, piece, free-form and rib meshes must emit accurate normals."""

import math
import os
import sys
import tempfile
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from ballance.core.nmo import Nmo
from ballance.core.obj import Mesh, read_obj
from ballance.kit.architecture import bar
from ballance.kit.floors import Floors
from ballance.kit.pieces import block, channel, funnel, pad, strip
from ballance.kit.rails import Ring
from ballance.kit.shapes import FLAT_SECTION, V_SECTION, platform_triangle, platform_wall, sweep
from ballance.route.build import build


def _face_normal(points):
    a, b, c = points
    ab = (b[0] - a[0], b[1] - a[1], b[2] - a[2])
    ac = (c[0] - a[0], c[1] - a[1], c[2] - a[2])
    nx = ab[1] * ac[2] - ab[2] * ac[1]
    ny = ab[2] * ac[0] - ab[0] * ac[2]
    nz = ab[0] * ac[1] - ab[1] * ac[0]
    length = math.sqrt(nx * nx + ny * ny + nz * nz)
    return (nx / length, ny / length, nz / length)


def _angle_deg(u, v):
    lu = math.sqrt(sum(c * c for c in u))
    lv = math.sqrt(sum(c * c for c in v))
    dot = max(-1.0, min(1.0, sum(a * b for a, b in zip(u, v)) / (lu * lv)))
    return math.degrees(math.acos(dot))


def _roundtrip(mesh: Mesh):
    with tempfile.TemporaryDirectory() as tmp:
        path = Path(tmp) / 'mesh.obj'
        mesh.write(path)
        return read_obj(path)


class MeshNormalTests(unittest.TestCase):
    def _assert_exact_face_normals(self, triangles):
        self.assertTrue(triangles)
        for tri in triangles:
            self.assertIsNotNone(tri.normals)
            fn = _face_normal(tri.points)
            for n in tri.normals:
                length = math.sqrt(sum(c * c for c in n))
                self.assertAlmostEqual(length, 1.0, places=4)
                self.assertLess(_angle_deg(n, fn), 0.01)

    def test_grid_floors_and_walls_emit_hard_edge_normals(self):
        floors = Floors()
        floors.area(0, -5, 10, 5, 0)
        floors.road(10, -2.5, 25, 2.5, 0, 5)
        floors.dock(25, -2.5, 25, 2.5)
        mesh = Mesh()
        floors.build(mesh)
        self._assert_exact_face_normals(_roundtrip(mesh))

    def test_off_grid_pieces_emit_hard_edge_normals(self):
        mesh = Mesh()
        funnel(mesh, 0, 0, (1, 0), 0.7, gap=1.5, end_wall=True)
        strip(mesh, 10, 0, (1, 0), 10.0, 0.7)
        channel(mesh, 20, 0, (1, 0), 10.0, 0.7)
        pad(mesh, 35, 0, 0.7, 'Floor_Trafo_Stone')
        block(mesh, 45, 0, -5.0, 0.7)
        triangles = _roundtrip(mesh)
        self._assert_exact_face_normals(triangles)
        pad_top = [
            t
            for t in triangles
            if t.material == 'Floor_Trafo_Stone' and all(abs(p[1] - 0.7) < 1e-6 for p in t.points)
        ]
        self.assertEqual(len(pad_top), 2)
        for t in pad_top:
            for n in t.normals:
                self.assertAlmostEqual(n[1], 1.0, places=5)

    def test_freeform_sweeps_and_polygons_emit_exact_face_normals(self):
        mesh = Mesh()
        sweep(mesh, 0, 0, Ring(0, 0, 0, 1, 0), Ring(10, 2, 0, 1, 0), 5, 5, V_SECTION, V_SECTION, 0, 2, cap_start=True, cap_end=True)
        sweep(mesh, 0, 0, Ring(10, 2, 0, 1, 0), Ring(15, 2, 0, 1, 0), 5, 10, V_SECTION, FLAT_SECTION, 2, 3)
        sweep(mesh, 0, 0, Ring(15, 2, 0, 1, 0), Ring(25, 2, 5, 0.70710678, 0.70710678), 10, 10, FLAT_SECTION, FLAT_SECTION, 3, 5)
        platform_triangle(mesh, 0, 0, [(0, 10, 0), (10, 10, 0), (10, 10, 10)], 5.0)
        platform_wall(mesh, 0, 0, (0, 10, 0), (10, 10, 0), (0, 0, -1), 5.0)
        self._assert_exact_face_normals(_roundtrip(mesh))

    def test_architecture_bars_emit_smooth_radial_normals_and_mix_cleanly(self):
        mesh = Mesh()
        pad(mesh, 0, 0, 0.0, 'Floor_Trafo_Wood')
        bar(mesh, (0, -2, 0), (10, 3, 0), radius=0.2)
        triangles = _roundtrip(mesh)
        bar_tris = [t for t in triangles if t.material == 'Rail']
        self.assertEqual(len(bar_tris), 16)
        for t in bar_tris:
            self.assertIsNotNone(t.normals)
            fn = _face_normal(t.points)
            for n in t.normals:
                self.assertAlmostEqual(math.sqrt(sum(c * c for c in n)), 1.0, places=5)
                # 8-sided cylinder: radial normal is 22.5 deg from each chord face
                self.assertLess(_angle_deg(n, fn), 25.0)

    def test_imported_nmo_floor_preserves_hard_edges(self):
        cli = os.environ.get('NMO_TEST_CLI')
        if not cli:
            self.skipTest('NMO_TEST_CLI not set')
        route = {
            'start': {'heading': '+x'},
            'sectors': [
                [
                    {'road': 10},
                    {
                        'floor_polygon': {
                            'outline': [[0, -5], [15, -5], [15, 5], [0, 5]],
                            'entry': {'edge': 3},
                            'exit': {'edge': 1},
                        }
                    },
                    {'road': 10},
                ]
            ],
        }
        with tempfile.TemporaryDirectory() as tmp:
            folder = Path(tmp)
            self.assertEqual(build(route, folder, None, 'Normals'), 0)
            nmo = Nmo(cli)
            level = folder / 'Level_01.NMO'
            nmo.run('patch', 'apply', '--project', str(folder / 'manifest.json'), '-o', str(level))
            out_dir = folder / 'exported'
            nmo.run(
                'mesh', 'export', '--out-dir', str(out_dir), '--name', 'A01_Floor_02_Mesh', str(level)
            )
            exported = next(out_dir.glob('*.obj'))
            self._assert_exact_face_normals(read_obj(exported))


if __name__ == '__main__':
    unittest.main()
