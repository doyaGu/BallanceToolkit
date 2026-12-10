"""What a build tells a map maker about a route that builds but does not do
what it says: fields the builder never reads, and balls that cannot get
past a mechanism. And the cached game meshes keeping up with the catalog."""

from __future__ import annotations

import contextlib
import io
import json
import os
import tempfile
import unittest
from pathlib import Path
from unittest import mock

from ballance.core.config import game_cache_dir
from ballance.extract import resources as extract_resources
from ballance.game.resources import INDEX, catalog, identity
from ballance.route.layout import Layout, where_in_route
from ballance.route.modules import NEEDS_BALL


def _route(sectors: list) -> dict:
    return {'schema_version': 1, 'start': {'x': 0, 'z': 0, 'heading': '+x'}, 'sectors': sectors}


def _area(**fields) -> dict:
    return {'area': [25, 25], 'railings': True, **fields}


def _warnings(route: dict) -> list[str]:
    with contextlib.redirect_stderr(io.StringIO()):
        return Layout(route).warnings


class UnreadFieldTests(unittest.TestCase):
    def test_a_misspelt_field_is_named_with_the_one_it_meant(self) -> None:
        route = _route(
            [
                [{'road': 25}, _area(eixt='left'), {'road': 10}],
                [{'road': 25}],
            ]
        )
        unread = [w for w in _warnings(route) if 'does not read' in w]
        self.assertEqual(
            unread,
            [
                "sector 1, piece 2 (area): the builder does not read 'eixt' "
                "(did you mean 'exit'?), so it changes nothing"
            ],
        )

    def test_fields_it_reads_notes_and_labels_raise_nothing(self) -> None:
        route = _route(
            [
                [
                    {'road': 25, 'railings': 'both', '_note': 'wide later', 'name': 'entry'},
                    _area(exit='left', id='hub'),
                    {'road': 10},
                ],
                [{'road': 25}],
            ]
        )
        self.assertEqual([w for w in _warnings(route) if 'does not read' in w], [])

    def test_the_warning_points_at_the_piece_for_the_preview(self) -> None:
        route = _route([[{'road': 25, 'lenght': 3}], [{'road': 25}]])
        with contextlib.redirect_stderr(io.StringIO()):
            layout = Layout(route)
        index = next(i for i, w in enumerate(layout.warnings) if 'lenght' in w)
        self.assertEqual(layout.warning_pointers[index], '/sectors/0/0')

    def test_pointers_read_as_sectors_pieces_branches_and_definitions(self) -> None:
        self.assertEqual(where_in_route('/sectors/0/1'), 'sector 1, piece 2')
        self.assertEqual(
            where_in_route('/sectors/3/7/branches/0/route/1'),
            'sector 4, piece 8, branch 1, piece 2',
        )
        self.assertEqual(
            where_in_route('/definitions/loop~1a/pieces/2'), "definition 'loop/a', piece 3"
        )


def _clashes(pieces: list) -> list[str]:
    from ballance.route.build import build

    route = _route([[{'road': 25}], pieces])
    with tempfile.TemporaryDirectory() as tmp:
        err = io.StringIO()
        with contextlib.redirect_stderr(err), contextlib.redirect_stdout(io.StringIO()):
            build(route, Path(tmp) / 'level', None, 'level')
    return [line for line in err.getvalue().splitlines() if "in the ball's way" in line]


class ClashTests(unittest.TestCase):
    def test_railed_roads_round_a_turn_are_in_no_ones_way(self) -> None:
        # a railing's clamp, flush with its road, reaches past the road's end
        for side in ('left', 'right'):
            for width in ('narrow', 'wide'):
                with self.subTest(side=side, width=width):
                    railed = {'railings': 'both', 'width': width}
                    pieces = [
                        {'road': 15, **railed},
                        {'turn': side},
                        {'road': 20, **railed},
                        {'road': 10, 'width': width},
                        {'road': 10},
                    ]
                    self.assertEqual(_clashes(pieces), [])

    def test_a_railing_over_a_road_coming_back_beside_it_still_is(self) -> None:
        pieces = [
            {'road': 15, 'railings': 'both'},
            {'turn': 'left'},
            {'turn': 'left'},
            {'road': 15, 'railings': 'both'},
            {'turn': 'right'},
            {'road': 10},
        ]
        found = _clashes(pieces)
        self.assertTrue(any("piece 1 (road) is in the ball's way over" in w for w in found), found)


class BallRuleTests(unittest.TestCase):
    def test_only_wood_and_stone_push_the_drawbridge_over(self) -> None:
        # a paper ball stands at its plank until the trial gives up
        self.assertEqual(NEEDS_BALL['P_Modul_25'][0], {'Stone', 'Wood'})


class CachedMeshTests(unittest.TestCase):
    def setUp(self) -> None:
        self._tmp = tempfile.TemporaryDirectory()
        self.root = Path(self._tmp.name)
        patcher = mock.patch.dict(os.environ, {'BALLANCE_CACHE_DIR': str(self.root / 'cache')})
        patcher.start()
        self.addCleanup(patcher.stop)
        self.addCleanup(self._tmp.cleanup)
        self.game = self.root / 'Ballance'
        (self.game / '3D Entities' / 'Level').mkdir(parents=True)
        (self.game / '3D Entities' / 'Level' / 'Level_03.NMO').write_bytes(b'level')
        self.folder = game_cache_dir(self.game, 'elements')
        self.folder.mkdir(parents=True)

    def _index(self, **hashes: str) -> None:
        records = {name: {'description_sha256': sha} for name, sha in hashes.items()}
        (self.folder / INDEX).write_text(
            json.dumps({'schema_version': 1, 'resources': records}), encoding='utf-8'
        )

    def test_a_changed_description_makes_the_cache_stale(self) -> None:
        self._index(Drawbridge='old', Flaps=identity(catalog()['Flaps']))
        self.assertEqual(extract_resources.stale_resources(self.folder), ['Drawbridge'])

    def test_an_up_to_date_cache_is_used_as_it_is(self) -> None:
        self._index(Flaps=identity(catalog()['Flaps']))
        with mock.patch.object(extract_resources, 'export_elements') as export:
            self.assertEqual(extract_resources.cached_elements(self.game, None), self.folder)
        export.assert_not_called()

    def test_a_stale_cache_is_extracted_again(self) -> None:
        self._index(Drawbridge='old')

        def export(_levels, out: Path) -> None:
            (out / INDEX).write_text('{"schema_version": 1, "resources": {}}', encoding='utf-8')
            (out / 'fresh.obj').write_text('', encoding='utf-8')

        lines: list[str] = []
        with mock.patch.object(extract_resources, 'export_elements', side_effect=export):
            folder = extract_resources.cached_elements(self.game, None, log=lines.append)
        self.assertTrue((folder / 'fresh.obj').is_file())
        self.assertIn('Drawbridge changed', lines[0])
        self.assertEqual(sorted(p.name for p in folder.parent.iterdir()), [folder.name])

    def test_a_stale_cache_is_not_taken_from_a_replaced_level(self) -> None:
        self._index(Drawbridge='old')
        level = self.game / '3D Entities' / 'Level' / 'Level_03.NMO'
        level.with_name(level.name + '.orig').write_bytes(b'original')
        with mock.patch.object(extract_resources, 'export_elements') as export:
            with self.assertRaisesRegex(RuntimeError, r'Level_03\.NMO is replaced.*--restore'):
                extract_resources.cached_elements(self.game, None)
        export.assert_not_called()


if __name__ == '__main__':
    unittest.main()
