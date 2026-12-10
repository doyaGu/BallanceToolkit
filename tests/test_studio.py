"""Settings, installing a level, watching a project and the map maker's commands."""

import io
import json
import os
import sys
import tempfile
import unittest
from contextlib import redirect_stdout
from pathlib import Path
from unittest import mock

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from ballance import cli, studio
from ballance.core import config
from ballance.route.adapters.dispatch import piece_kind_error
from ballance.route.ir.specs import PIECE_CATALOG
from ballance.route.schema import route_schema


class SettingsTests(unittest.TestCase):
    def setUp(self) -> None:
        self.tmp = tempfile.TemporaryDirectory()
        self.root = Path(self.tmp.name)
        self.env = mock.patch.dict(
            os.environ, {'BALLANCE_CONFIG': str(self.root / 'user.toml')}, clear=False
        )
        self.env.start()
        for setting in config.SETTINGS:
            os.environ.pop(setting.env, None)
        config._applied.clear()

    def tearDown(self) -> None:
        self.env.stop()
        config._applied.clear()
        self.tmp.cleanup()

    def test_project_file_beats_user_file_and_environment_beats_both(self) -> None:
        config.write(self.root / 'user.toml', {'nmo': '/user/nmo', 'game': '/user/game'})
        project = self.root / 'level'
        (project / 'deep').mkdir(parents=True)
        (project / config.PROJECT_FILE).write_text('game = "../Ballance"\n', encoding='utf-8')

        values = config.resolved(project / 'deep')
        self.assertEqual(values['nmo'], (str(Path('/user/nmo').resolve()), 'user'))
        self.assertEqual(values['game'], (str((self.root / 'Ballance').resolve()), 'project'))

        config.apply(project / 'deep')
        self.assertEqual(os.environ['BALLANCE'], str((self.root / 'Ballance').resolve()))
        self.assertEqual(config.resolved(project / 'deep')['game'][1], 'project')

        os.environ['NMO'] = '/env/nmo'
        self.assertEqual(config.resolved(project)['nmo'], ('/env/nmo', 'env'))

    def test_unknown_settings_are_refused_with_the_known_ones(self) -> None:
        path = self.root / 'user.toml'
        path.write_text('gmae = "/x"\n', encoding='utf-8')
        with self.assertRaisesRegex(ValueError, "unknown settings \\['gmae'\\]"):
            config.read(path)
        with self.assertRaisesRegex(ValueError, 'unknown setting'):
            studio.set_setting('gmae', '/x', project=False)

    def test_config_set_and_unset_round_trip(self) -> None:
        with redirect_stdout(io.StringIO()):
            self.assertEqual(cli.main(['config', 'set', 'game', str(self.root)]), 0)
        self.assertEqual(config.read(self.root / 'user.toml'), {'game': str(self.root.resolve())})
        with redirect_stdout(io.StringIO()):
            self.assertEqual(cli.main(['config', 'unset', 'game']), 0)
        self.assertEqual(config.read(self.root / 'user.toml'), {})

    def test_game_argument_defaults_to_the_setting(self) -> None:
        import argparse

        parser = argparse.ArgumentParser()
        config.add_game_argument(parser)
        with self.assertRaises(SystemExit), mock.patch('sys.stderr', io.StringIO()):
            parser.parse_args([])
        os.environ['BALLANCE'] = str(self.root)
        parser = argparse.ArgumentParser()
        config.add_game_argument(parser)
        self.assertEqual(parser.parse_args([]).game, self.root)


class InstallTests(unittest.TestCase):
    def setUp(self) -> None:
        self.tmp = tempfile.TemporaryDirectory()
        self.game = Path(self.tmp.name) / 'Ballance'
        (self.game / '3D Entities' / 'Level').mkdir(parents=True)
        self.level = Path(self.tmp.name) / 'mine.nmo'
        self.level.write_bytes(b'custom')

    def tearDown(self) -> None:
        self.tmp.cleanup()

    def test_slot_install_keeps_the_original_once_and_restores_it(self) -> None:
        original = studio.level_slot(self.game, 2)
        original.write_bytes(b'original')
        studio.install_level(self.level, self.game, slot=2, name=None)
        studio.install_level(self.level, self.game, slot=2, name=None)
        self.assertEqual(original.read_bytes(), b'custom')
        self.assertEqual(original.with_name('Level_02.NMO.orig').read_bytes(), b'original')
        studio.restore_level(self.game, 2)
        self.assertEqual(original.read_bytes(), b'original')
        self.assertIsNone(studio.restore_level(self.game, 2)['restored'])

    def test_maps_install_needs_the_mod_loader(self) -> None:
        with self.assertRaisesRegex(FileNotFoundError, 'Mod Loader'):
            studio.install_level(self.level, self.game, slot=None, name=None)
        (self.game / 'ModLoader').mkdir()
        result = studio.install_level(self.level, self.game, slot=None, name='Nice Map')
        self.assertEqual(
            Path(result['installed']), self.game / 'ModLoader' / 'Maps' / 'Nice Map.nmo'
        )

    def test_slots_are_the_thirteen_levels(self) -> None:
        with self.assertRaisesRegex(ValueError, '1..13'):
            studio.level_slot(self.game, 14)


class WatchTests(unittest.TestCase):
    def test_snapshot_sees_sources_and_skips_the_build_folder(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            (root / 'route.json').write_text('{}', encoding='utf-8')
            (root / 'build').mkdir()
            (root / 'build' / 'out.json').write_text('{}', encoding='utf-8')
            (root / '.git').mkdir()
            (root / '.git' / 'x.json').write_text('{}', encoding='utf-8')
            (root / 'notes.txt').write_text('', encoding='utf-8')
            before = studio.snapshot(root, (root / 'build',))
            self.assertEqual(sorted(Path(p).name for p in before), ['route.json'])
            (root / 'route.json').write_text('{"a": 1}', encoding='utf-8')
            after = studio.snapshot(root, (root / 'build',))
            self.assertEqual(studio.changed(before, after), [str((root / 'route.json').resolve())])


class CommandTests(unittest.TestCase):
    def test_scripts_run_under_the_ballance_name(self) -> None:
        buf = io.StringIO()
        with redirect_stdout(buf):
            code = cli.main(['play', '--help'])
        self.assertEqual(code, 0)
        self.assertTrue(buf.getvalue().startswith('usage: ballance play'))

    def test_every_script_command_has_its_script(self) -> None:
        for name, command in studio.SCRIPT_COMMANDS.items():
            self.assertTrue((studio.scripts_dir() / command.script).is_file(), name)

    def test_a_misspelled_piece_kind_names_the_meant_one(self) -> None:
        self.assertIn("'raod' -> 'road'", piece_kind_error({'raod': 25}, []))
        self.assertIn(
            'names 2: rail, turn', piece_kind_error({'rail': 1, 'turn': 90}, ['rail', 'turn'])
        )
        self.assertIn('one of: area', piece_kind_error({'zzz': 1}, []))

    def test_pipeline_lines_show_pack_findings_and_review_reasons(self) -> None:
        base = Path('/p')
        lines = cli._pipeline_lines(
            {
                'build': {'dir': '/p/build/project'},
                'pack': {
                    'output': '/p/build/x.nmo',
                    'size_bytes': 4096,
                    'errors': 0,
                    'warnings': 1,
                    'findings': [{'severity': 'warning', 'code': 'W1', 'message': 'odd'}],
                },
                'verify': {'status': 'review', 'reasons': ['camera needs a look']},
            },
            'review',
            base,
        )
        self.assertIn('pack     build/x.nmo (4 KB, 0 errors, 1 warnings)', lines)
        self.assertIn('         warning W1: odd', lines)
        self.assertIn('         review: camera needs a look', lines)
        self.assertEqual(lines[-1], 'pipeline: review')


class SchemaTests(unittest.TestCase):
    def test_schema_offers_every_piece_kind_templates_and_resources(self) -> None:
        schema = route_schema()
        refs = {item['$ref'] for item in schema['$defs']['piece']['anyOf']}
        for kind in PIECE_CATALOG.all_kinds():
            self.assertIn(f'#/$defs/piece_{kind}', refs)
            self.assertEqual(schema['$defs'][f'piece_{kind}']['required'], [kind])
        self.assertIn('#/$defs/use', refs)
        self.assertIn('Diamond', schema['$defs']['resource']['properties']['resource']['enum'])
        self.assertEqual(schema['properties']['start']['properties']['heading']['enum'][0], '+x')

    def test_new_projects_reference_a_fresh_schema(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            project = Path(tmp) / 'level'
            with redirect_stdout(io.StringIO()):
                self.assertEqual(cli.main(['new', str(project), '--json']), 0)
            route = json.loads((project / 'route.json').read_text(encoding='utf-8'))
            self.assertEqual(route['$schema'], cli.SCHEMA_PATH)
            written = json.loads((project / cli.SCHEMA_PATH).read_text(encoding='utf-8'))
            self.assertEqual(written, route_schema())
            self.assertEqual((project / '.gitignore').read_text(encoding='utf-8'), 'build/\n')


if __name__ == '__main__':
    unittest.main()
