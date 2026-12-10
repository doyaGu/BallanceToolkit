"""The piece guide, its gallery, and the live preview `ballance dev` serves."""

from __future__ import annotations

import contextlib
import io
import json
import tempfile
import unittest
import urllib.request
from pathlib import Path

from ballance import cli
from ballance.core.jsonlines import pointer_lines, pointer_value
from ballance.live import LivePreview, error_place, serve
from ballance.route import guide
from ballance.route.build import build
from ballance.route.ir.specs import PIECE_CATALOG
from ballance.extract.scene import load_project
from ballance.view.web3d import TextureFolder, web_scene


def _build_quietly(route: dict, out: Path) -> int:
    with contextlib.redirect_stdout(io.StringIO()), contextlib.redirect_stderr(io.StringIO()):
        return build(route, out, None, out.name)


class GuideTests(unittest.TestCase):
    def test_every_piece_kind_has_an_entry(self) -> None:
        kinds = {entry['kind'] for entry in guide.entries()}
        self.assertEqual(kinds, set(PIECE_CATALOG.all_kinds()))

    def test_every_example_builds(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            for entry in guide.entries():
                with self.subTest(entry['id']):
                    route = guide.example_route(entry)
                    self.assertEqual(_build_quietly(route, Path(tmp) / guide.slug(entry)), 0)
                    for pointer in guide.featured_pointers(entry):
                        self.assertIsNotNone(pointer_value(route, pointer))

    def test_entries_are_found_by_kind_module_or_title(self) -> None:
        self.assertEqual(guide.find('road')['id'], 'road')
        self.assertEqual(guide.find('P_Modul_03')['id'], 'module:P_Modul_03')
        self.assertEqual(guide.find('lift')['id'], 'module:P_Modul_03')
        with self.assertRaisesRegex(ValueError, 'did you mean Lift'):
            guide.find('lfit')

    def test_the_pieces_command_lists_and_describes(self) -> None:
        out = io.StringIO()
        with contextlib.redirect_stdout(out):
            self.assertEqual(cli.main(['pieces']), 0)
            self.assertEqual(cli.main(['pieces', 'beam_turn']), 0)
        text = out.getvalue()
        self.assertIn('mechanisms:', text)
        self.assertIn('Beam turn (beam_turn, rails)', text)
        self.assertIn('{"beam_turn": "left"},', text)


class PointerLineTests(unittest.TestCase):
    def test_each_pointer_names_the_line_its_value_starts_on(self) -> None:
        text = '{\n  "a": [\n    {"b": 1},\n    2\n  ],\n  "c/d": {\n    "e": "x"\n  }\n}\n'
        lines = pointer_lines(text)
        self.assertEqual(lines[''], 1)
        self.assertEqual(lines['/a'], 2)
        self.assertEqual(lines['/a/0'], 3)
        self.assertEqual(lines['/a/0/b'], 3)
        self.assertEqual(lines['/a/1'], 4)
        self.assertEqual(lines['/c~1d/e'], 7)
        self.assertEqual(pointer_value(json.loads(text), '/c~1d/e'), 'x')
        self.assertIsNone(pointer_value(json.loads(text), '/a/9'))

    def test_errors_lead_to_the_line_of_the_piece_they_name(self) -> None:
        route_text = '{"sectors": [\n  [\n    {"road": 10},\n    {"raod": 5}\n  ]\n]}\n'
        place = error_place('sector 1, piece 2 [route/x at /sectors/0/1]: no kind', route_text)
        self.assertEqual(place, {'pointer': '/sectors/0/1', 'line': 4})
        inside = error_place('bad width at /sectors/0/1/width/3', route_text)
        self.assertEqual(inside['pointer'], '/sectors/0/1')
        syntax = error_place('Expecting value: line 7 column 3 (char 40)', None)
        self.assertEqual(syntax['line'], 7)


class LivePreviewTests(unittest.TestCase):
    def test_the_page_shows_each_piece_where_it_is_drawn(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            route = guide.example_route(guide.find('area'))
            route_file = root / 'route.json'
            route_file.write_text(json.dumps(route, indent=2), encoding='utf-8')
            project = root / 'build' / 'project'
            self.assertEqual(_build_quietly(route, project), 0)
            live = LivePreview(route_file, project, None, name='demo')
            live.built(['pipeline: passed'])
            state = live.state
            self.assertEqual(
                (state['status'], state['name'], state['scene']), ('passed', 'demo', 1)
            )
            low, high = live.scene.meta['bounds']
            self.assertEqual(len(state['pieces']), 4)  # 3 in sector 1, 1 in sector 2
            for piece in state['pieces']:
                x, y, z = piece['at']
                self.assertTrue(
                    low[0] - 1 <= x <= high[0] + 1 and low[2] - 1 <= z <= high[2] + 1, piece
                )
            area = next(p for p in state['pieces'] if p['kind'] == 'area')
            self.assertEqual(area['line'], pointer_lines(route_file.read_text())['/sectors/0/1'])
            self.assertIn('"area"', area['json'])

            live.failed('sector 1, piece 2 [x at /sectors/0/1]: broken')
            self.assertEqual(live.state['error']['line'], area['line'])
            self.assertGreater(live.state['version'], state['version'])

            server, address = serve(live, 0)
            try:
                with urllib.request.urlopen(address + 'state') as reply:
                    self.assertEqual(json.load(reply)['status'], 'failed')
                with urllib.request.urlopen(address) as reply:
                    self.assertIn(b'Ballance level', reply.read())
                with urllib.request.urlopen(address + 'scene.json') as reply:
                    meta = json.load(reply)
                with urllib.request.urlopen(address + 'scene.bin') as reply:
                    self.assertEqual(len(reply.read()), meta['triangles'] * 3 * 8 * 4)
                with urllib.request.urlopen(address + 'view3d.js') as reply:
                    self.assertIn(b'class View3D', reply.read())
            finally:
                server.shutdown()
                server.server_close()


class BuildWarningTests(unittest.TestCase):
    def test_warnings_name_the_piece_they_are_about(self) -> None:
        route = guide.example_route(guide.find('road'))
        # the track doubles back over its own start, and ends on a paper ball
        route['sectors'][0] = [
            {'road': 10},
            {'trafo': 'paper'},
            {'road': 10},
            {'rail': 15},
            {'beam': 40},
            {'beam_turn': 'left'},
            {'beam': 40},
            {'rail': 15},
            {'road': 10},
        ]
        with tempfile.TemporaryDirectory() as tmp:
            out = Path(tmp) / 'warned'
            self.assertEqual(_build_quietly(route, out), 0)
            found = json.loads((out / 'build_warnings.json').read_text(encoding='utf-8'))
        by_text = {item['message']: item['pointer'] for item in found}
        balloon = next(m for m in by_text if 'reaches the balloon as paper' in m)
        self.assertIsNone(by_text[balloon])  # about the whole route, not one piece
        pointers = {pointer for pointer in by_text.values() if pointer}
        self.assertTrue(pointers)
        for pointer in pointers:
            self.assertIsNotNone(pointer_value(route, pointer))


class WebSceneTests(unittest.TestCase):
    def test_batches_cover_every_triangle_once_with_the_materials_shading(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            project = Path(tmp) / 'rail'
            self.assertEqual(_build_quietly(guide.example_route(guide.find('rail')), project), 0)
            objects = load_project(project)
            scene = web_scene(objects, TextureFolder(None))
        total = sum(o.triangle_count for o in objects if o.visible and o.name != 'SkyLayer')
        self.assertEqual(scene.meta['triangles'], total)
        self.assertEqual(len(scene.data), total * 3 * 8 * 4)
        spans = sorted((b['first'], b['count']) for b in scene.meta['batches'])
        self.assertEqual(spans[0][0], 0)
        for (first, count), (after, _) in zip(spans, spans[1:]):
            self.assertEqual(first + count, after)
        rails = [b for b in scene.meta['batches'] if b['material'] == 'Rail']
        self.assertTrue(rails and all(b['environment'] for b in rails))  # reflected, as in the game
        self.assertTrue(all(len(b['diffuse']) == 4 for b in scene.meta['batches']))


if __name__ == '__main__':
    unittest.main()
