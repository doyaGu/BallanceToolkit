"""Tests for extracting level meshes."""

import math
import tempfile
from unittest.mock import patch
import sys
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from ballance.core.nmo import turn
from ballance.core.obj import read_obj
from ballance.extract import elements, resources


class BallanceTests(unittest.TestCase):
    def test_chain_cut_reports_each_written_mesh(self):
        cut = elements.ChainCut(
            'Log', 'Level_01.NMO', 'floor', (0, 1, 0, 1, 0, 1), (0, 1, 0, 1, 0, 1), 1, 2
        )

        class Levels:
            by_name = {'level_01.nmo': Path('Level_01.NMO')}
            files = []

            def objects(self, path):
                return {'floor': {'world_matrix': '(1,0,0,0;0,1,0,0;0,0,1,0;0,0,0,1)'}}

            def faces(self, path, obj):
                return [], ''

        with (
            tempfile.TemporaryDirectory() as folder,
            patch.object(elements, 'CUTS', [cut]),
            patch.object(elements, 'KINDS', []),
        ):
            found = resources.export_elements(Levels(), Path(folder))
            self.assertEqual(set(found), set(elements.every_kind()))
            self.assertTrue(all((Path(folder) / f'{name}.obj').is_file() for name in found))
            self.assertEqual(found['Log_1'], 'Level_01.NMO:floor')

            class MissingFloor(Levels):
                def objects(self, path):
                    return {}

            self.assertEqual(resources.export_elements(MissingFloor(), Path(folder)), {})

    def test_turn_uses_inverse_transpose_and_normalizes_for_non_uniform_scale(self):
        # Diagonal non-uniform scale like Level_04's A04_Towers.
        sx, sy, sz = 0.9146, 0.9146, 0.9791
        matrix = [
            sx, 0.0, 0.0, 0.0,
            0.0, sy, 0.0, 0.0,
            0.0, 0.0, sz, 0.0,
            0.0, 0.0, 0.0, 1.0,
        ]
        n = (1.0 / math.sqrt(2.0), 0.0, 1.0 / math.sqrt(2.0))
        out = turn(matrix, n)
        self.assertAlmostEqual(math.sqrt(sum(v * v for v in out)), 1.0, places=6)
        # Transformed tangent (1, 0, -1) -> (sx, 0, -sz) must stay orthogonal to out.
        self.assertAlmostEqual(out[0] * sx - out[2] * sz, 0.0, places=6)

        # Reflection flips normal cleanly and stays unit length.
        mirror = [
            -1.0, 0.0, 0.0, 0.0,
            0.0, 1.0, 0.0, 0.0,
            0.0, 0.0, 1.0, 0.0,
            0.0, 0.0, 0.0, 1.0,
        ]
        self.assertEqual(turn(mirror, (1.0, 0.0, 0.0)), (-1.0, 0.0, 0.0))

    def test_clip_renormalizes_interpolated_normals(self):
        poly = [
            ((-1.0, 0.0, 0.0), (0.0, 0.0), (1.0, 0.0, 0.0)),
            ((1.0, 0.0, 0.0), (1.0, 0.0), (0.0, 1.0, 0.0)),
            ((1.0, 1.0, 0.0), (1.0, 1.0), (0.0, 1.0, 0.0)),
        ]
        clipped = elements._clip(poly, axis=0, bound=0.0, sign=1.0)
        for _, _, n in clipped:
            self.assertAlmostEqual(math.sqrt(sum(v * v for v in n)), 1.0, places=6)

    def test_write_faces_drops_triangles_collapsed_by_snap(self):
        # Two vertices snap onto (7.5, 0.0, -2.5), collapsing the first triangle.
        collapsed = (
            'Floor_Top_Flat',
            [
                ((7.48, 0.0, -2.5), (0.0, 0.0), (0.0, 1.0, 0.0)),
                ((7.52, 0.0, -2.5), (1.0, 0.0), (0.0, 1.0, 0.0)),
                ((5.0, 0.0, -2.5), (0.5, 1.0), (0.0, 1.0, 0.0)),
            ],
        )
        valid = (
            'Floor_Top_Flat',
            [
                ((0.0, 0.0, 0.0), (0.0, 0.0), (0.0, 1.0, 0.0)),
                ((2.5, 0.0, 0.0), (1.0, 0.0), (0.0, 1.0, 0.0)),
                ((0.0, 0.0, 2.5), (0.0, 1.0), (0.0, 1.0, 0.0)),
            ],
        )
        with tempfile.TemporaryDirectory() as folder:
            out = Path(folder)
            elements.write_faces([collapsed, valid], [''], (0.0, 0.0, 0.0), 'Floor_Octagon', out)
            tris = read_obj(out / 'Floor_Octagon.obj')
            self.assertEqual(len(tris), 1)

    def test_write_faces_deduplicates_corners_groups_materials_and_normalizes_neg_zero(self):
        a = ((-0.0, 0.0, 0.0), (0.0, 0.0), (0.0, 1.0, 0.0))
        b = ((1.0, -1e-9, 0.0), (1.0, 0.0), (0.0, 1.0, 0.0))
        c = ((0.0, 0.0, 1.0), (0.0, 1.0), (0.0, 1.0, 0.0))
        d = ((1.0, 0.0, 1.0), (1.0, 1.0), (0.0, 1.0, 0.0))
        faces = [
            ('MatA', [a, b, c]),
            ('MatB', [b, d, c]),
            ('MatA', [b, d, c]),
        ]
        with tempfile.TemporaryDirectory() as folder:
            out = Path(folder)
            elements.write_faces(faces, [''], (0.0, 0.0, 0.0), 'Custom_Part', out)
            text = (out / 'Custom_Part.obj').read_text(encoding='utf-8')
            self.assertNotIn('-0.000000', text)
            self.assertEqual(sum(1 for ln in text.splitlines() if ln.startswith('v ')), 4)
            usemtls = [ln for ln in text.splitlines() if ln.startswith('usemtl ')]
            self.assertEqual(usemtls, ['usemtl MatA', 'usemtl MatB'])
            self.assertEqual(len(read_obj(out / 'Custom_Part.obj')), 3)


if __name__ == '__main__':
    unittest.main()
