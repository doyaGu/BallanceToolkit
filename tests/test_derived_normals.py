"""The route build leaves out the normals the game rebuilds alike."""

from __future__ import annotations

import json
import os
import sys
import tempfile
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from ballance.core.obj import Mesh, drop_derivable_normals  # noqa: E402
from ballance.route.build import derive_normals  # noqa: E402


def _box_mesh() -> Mesh:
    """A closed unit box, each side its own corners and face normal."""
    mesh = Mesh()
    sides = [
        ((0, 0, 1), [(0, 0, 1), (1, 0, 1), (1, 1, 1), (0, 1, 1)]),
        ((0, 0, -1), [(0, 0, 0), (0, 1, 0), (1, 1, 0), (1, 0, 0)]),
        ((1, 0, 0), [(1, 0, 0), (1, 1, 0), (1, 1, 1), (1, 0, 1)]),
        ((-1, 0, 0), [(0, 0, 0), (0, 0, 1), (0, 1, 1), (0, 1, 0)]),
        ((0, 1, 0), [(0, 1, 0), (0, 1, 1), (1, 1, 1), (1, 1, 0)]),
        ((0, -1, 0), [(0, 0, 0), (1, 0, 0), (1, 0, 1), (0, 0, 1)]),
    ]
    uvs = [(0, 0), (1, 0), (1, 1), (0, 1)]
    for facing, points in sides:
        mesh.quad('Floor_Top_Flat', facing, *zip(points, uvs))
    return mesh


def _lines(path: Path, prefix: str) -> list[str]:
    text = path.read_text(encoding='utf-8')
    return [line for line in text.splitlines() if line.startswith(prefix)]


class DropDerivableNormalsTests(unittest.TestCase):
    def setUp(self) -> None:
        self._tmp = tempfile.TemporaryDirectory(prefix='normals-')
        self.root = Path(self._tmp.name)

    def tearDown(self) -> None:
        self._tmp.cleanup()

    def test_face_normals_are_left_out_and_the_rest_kept(self) -> None:
        path = self.root / 'box.obj'
        _box_mesh().write(path)
        points, uvs, faces = _lines(path, 'v '), _lines(path, 'vt '), _lines(path, 'f ')
        self.assertEqual(len(_lines(path, 'vn ')), 24)

        self.assertTrue(drop_derivable_normals(path))
        self.assertEqual(_lines(path, 'vn '), [])
        self.assertEqual(_lines(path, 'v '), points)
        self.assertEqual(_lines(path, 'vt '), uvs)
        self.assertEqual(_lines(path, 'usemtl '), ['usemtl Floor_Top_Flat'])
        self.assertEqual(
            _lines(path, 'f '),
            ['f ' + ' '.join('/'.join(w.split('/')[:2]) for w in f[2:].split()) for f in faces],
        )
        self.assertFalse(drop_derivable_normals(path))  # nothing left to drop

    def test_smooth_normals_the_game_would_not_rebuild_stay(self) -> None:
        mesh = Mesh()
        tilted = (0.0, 0.6, 0.8)
        mesh.triangle(
            'Rail',
            (0, 0, 1),
            ((0, 0, 0), (0, 0), tilted),
            ((1, 0, 0), (1, 0), tilted),
            ((0, 1, 0), (0, 1), tilted),
        )
        path = self.root / 'smooth.obj'
        mesh.write(path)
        before = path.read_bytes()
        self.assertFalse(drop_derivable_normals(path))
        self.assertEqual(path.read_bytes(), before)

    def test_zero_normals_and_other_layouts_stay(self) -> None:
        cases = {
            # stored zero normals are a choice the game keeps
            'zero': 'v 0 0 0\nv 1 0 0\nv 0 1 0\nvn 0 0 0\nvn 0 0 0\nvn 0 0 0\n'
            'f 1//1 2//2 3//3\n',
            # corners that don't index their own normal
            'shared': 'v 0 0 0\nv 1 0 0\nv 0 1 0\nvn 0 0 1\nf 1//1 2//1 3//1\n',
            'quad': 'v 0 0 0\nv 1 0 0\nv 1 1 0\nv 0 1 0\n'
            'vn 0 0 1\nvn 0 0 1\nvn 0 0 1\nvn 0 0 1\nf 1//1 2//2 3//3 4//4\n',
            'lines': 'v 0 0 0\nv 1 0 0\nv 0 1 0\nvn 0 0 1\nvn 0 0 1\nvn 0 0 1\n'
            'f 1//1 2//2 3//3\nl 1 2\n',
        }
        for name, text in cases.items():
            with self.subTest(case=name):
                path = self.root / f'{name}.obj'
                path.write_text(text, encoding='utf-8')
                self.assertFalse(drop_derivable_normals(path))
                self.assertEqual(path.read_text(encoding='utf-8'), text)

    def test_build_pass_skips_game_meshes_and_script_objects(self) -> None:
        for name in ('drawn', 'game', 'moved', 'shared'):
            _box_mesh().write(self.root / f'{name}.obj')
        objects = [
            {'name': 'Drawn', 'mesh': {'obj': 'drawn.obj'}},
            {'name': 'Again', 'mesh': {'of': 'Drawn'}},
            {'name': 'Game', 'mesh': {'obj': 'game.obj'}},
            {'name': 'Moved', 'mesh': {'obj': 'moved.obj'}},
            {'name': 'Rider', 'mesh': {'of': 'Shared'}},
            {'name': 'Shared', 'mesh': {'obj': 'shared.obj'}},
        ]
        manifest = {'scenes': [{'objects': objects}]}
        scripts = {
            'scripts': [
                {'kind': 'rotate', 'target': 'Moved'},
                {'kind': 'shuttle', 'target': 'Rider'},
            ]
        }
        (self.root / 'scripts.json').write_text(json.dumps(scripts), encoding='utf-8')
        changed = derive_normals(self.root, manifest, {'game.obj'})
        self.assertEqual(changed, ['drawn.obj'])
        self.assertEqual(_lines(self.root / 'drawn.obj', 'vn '), [])
        for kept in ('game.obj', 'moved.obj', 'shared.obj'):
            self.assertEqual(len(_lines(self.root / kept, 'vn ')), 24, kept)


@unittest.skipUnless(os.environ.get('NMO_TEST_CLI'), 'needs the nmo CLI (NMO_TEST_CLI)')
class DerivedNormalsPackTests(unittest.TestCase):
    def test_packed_mesh_keeps_its_vertices_and_the_game_rebuilds_normals(self) -> None:
        from ballance.core import project
        from ballance.core.nmo import Nmo
        from ballance.extract.scene import load as load_scene

        nmo = Nmo(os.environ['NMO_TEST_CLI'])
        with tempfile.TemporaryDirectory(prefix='normals-pack-') as tmp:
            root = Path(tmp)
            levels = {}
            for label, drop in (('stored', False), ('derived', True)):
                folder = root / label
                folder.mkdir()
                _box_mesh().write(folder / 'box.obj')
                if drop:
                    self.assertTrue(drop_derivable_normals(folder / 'box.obj'))
                box = {'name': 'Box', 'class': 'CK3dObject', 'mesh': {'obj': 'box.obj'}}
                manifest = {
                    'version': 1,
                    'document': {'name': 'Box', 'kind': 'objects'},
                    'materials': [{'name': 'Floor_Top_Flat', 'diffuse': [1, 1, 1, 1]}],
                    'scenes': [{'name': 'Box', 'objects': [box]}],
                }
                (folder / 'manifest.json').write_text(json.dumps(manifest), encoding='utf-8')
                levels[label] = root / f'{label}.nmo'
                project.pack_release(folder, levels[label], nmo, compress=9, checker=None)

            views = {
                label: nmo.mesh_views(path, include_materials=False)
                for label, path in levels.items()
            }
            if views['stored'] is None:
                self.skipTest('mesh views need the native libnmo library')
            stored = next(iter(views['stored'].values()))
            derived = next(iter(views['derived'].values()))
            self.assertEqual(derived.vertex_count, stored.vertex_count)
            self.assertEqual(list(derived.unpack_indices()), list(stored.unpack_indices()))
            self.assertFalse(derived.zero_normals_stored)
            self.assertTrue(all(row[3:6] == (0.0, 0.0, 0.0) for row in derived.iter_vertices()))
            self.assertEqual(
                [row[:3] + row[6:] for row in derived.iter_vertices()],
                [row[:3] + row[6:] for row in stored.iter_vertices()],
            )

            rebuilt = load_scene(levels['derived'], nmo)[0].triangles
            explicit = load_scene(levels['stored'], nmo)[0].triangles
            self.assertEqual(len(rebuilt), len(explicit))
            for a, b in zip(rebuilt, explicit):
                for n, m in zip(a.normals, b.normals):
                    self.assertTrue(all(abs(x - y) < 1e-5 for x, y in zip(n, m)), (n, m))


if __name__ == '__main__':
    unittest.main()
