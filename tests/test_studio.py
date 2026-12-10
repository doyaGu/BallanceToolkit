"""Settings, installing a level, watching a project and the map maker's commands."""

import io
import json
import os
import sys
import tempfile
import time
import unittest
from contextlib import redirect_stdout
from pathlib import Path
from unittest import mock

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from ballance import cli, studio
from ballance.core import config
from ballance.core.nmo import Nmo
from ballance.extract.summary import level_summary
from ballance.route.adapters.dispatch import piece_kind_error
from ballance.route.ir.specs import PIECE_CATALOG
from ballance.route.schema import route_schema


class CompareTests(unittest.TestCase):
    """compare's field-by-field diffs read as what a map maker did."""

    def changes(self):
        from ballance.verify.compare import DiffItem

        moved = ([1.0, 2.0, 3.0], [4.0, 6.0, 3.0])
        diffs = [
            DiffItem('group', 'Sector_02', 'members differ', [('P_Box_02', 'CK3dObject')], []),
            DiffItem('group', 'P_Box', 'members differ', [('P_Box_02', 'CK3dObject')], []),
            DiffItem('entity', 'P_Box_02', 'missing entity in candidate (count=1)', 1, 0),
            DiffItem('transform', 'P_Box_01', 'world_matrix differs', *moved),
            DiffItem('mesh', 'P_Box_01', 'world_bbox differs', None, None),
            DiffItem('transform', 'P_Wheel', 'world_matrix differs', [0, 0, 0], [0, 0, 0]),
            DiffItem(
                'group', 'Sector_01', 'members differ', [('A', 'CK3dObject')], [('B', 'CK3dObject')]
            ),
            DiffItem('entity', 'A', 'missing entity in candidate (count=1)', 1, 0),
            DiffItem('entity', 'B', 'extra entity in candidate (count=1)', 0, 1),
            DiffItem('group', 'Sector_03', 'members differ', [('P_Fan', 'CK3dObject')], []),
            DiffItem('group', 'Sector_04', 'members differ', [], [('P_Fan', 'CK3dObject')]),
            DiffItem('visibility', 'P_Lamp', 'visibility differs (True vs False)', True, False),
            DiffItem('material', 'Rail', 'material parameters or texture differ', {}, {}),
            DiffItem('group', 'P_Modul_37', 'extra group in candidate (1 members)', None, 1),
            DiffItem('checkpoint', 'PC_Checkpoints', 'marker list differs', ['C1'], ['C1', 'C2']),
        ]
        return studio.describe_changes(diffs, {'A': [5, 0, 5]}, {'B': [5, 0, 5]})

    def test_each_object_says_what_happened_to_it(self) -> None:
        found = {item['name']: item['changes'] for item in self.changes()['objects']}
        self.assertEqual(found['P_Box_02'], {'removed': 'was in sector 2, P_Box'})
        self.assertEqual(found['P_Box_01'], {'moved': '(1, 2, 3) to (4, 6, 3), 5 units'})
        self.assertEqual(found['P_Wheel'], {'turned': 'turned or scaled in place'})
        self.assertEqual(found['B'], {'renamed': 'was A'})  # same place, same groups
        self.assertNotIn('A', found)
        self.assertEqual(found['P_Fan'], {'regrouped': 'out of sector 3, into sector 4'})
        self.assertEqual(found['P_Lamp'], {'hidden': ''})

    def test_groups_materials_and_markers_are_summed_up(self) -> None:
        changes = self.changes()
        self.assertEqual(changes['groups'], {'added': ['P_Modul_37']})
        self.assertEqual(changes['materials'], {'changed': ['Rail']})
        self.assertEqual(changes['other'], ['PC_Checkpoints: 1 to 2 markers, adds C2'])
        self.assertEqual(
            studio.change_tally(changes),
            '1 removed, 1 renamed, 1 moved, 1 turned, 1 hidden, 1 regrouped',
        )
        lines = studio.change_lines(changes)
        self.assertTrue(lines[0].startswith('  removed   P_Box_02'))
        self.assertIn('  groups added: P_Modul_37', lines)

    def test_a_rename_needs_the_same_place(self) -> None:
        from ballance.verify.compare import DiffItem

        diffs = [
            DiffItem('entity', 'A', 'missing entity in candidate (count=1)', 1, 0),
            DiffItem('entity', 'B', 'extra entity in candidate (count=1)', 0, 1),
        ]
        found = studio.describe_changes(diffs, {'A': [0, 0, 0]}, {'B': [9, 0, 0]})['objects']
        self.assertEqual(sorted(next(iter(i['changes'])) for i in found), ['added', 'removed'])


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
        os.environ.pop('BALLANCE_GAME_DIR', None)  # the game's other name, read by --game too
        config._applied.clear()

    def tearDown(self) -> None:
        self.env.stop()
        config._applied.clear()
        self.tmp.cleanup()

    def test_project_file_beats_user_file_and_environment_beats_both(self) -> None:
        user_nmo = str((self.root / 'user' / 'nmo').resolve())  # absolute on every platform
        config.write(self.root / 'user.toml', {'nmo': user_nmo, 'game': '/user/game'})
        project = self.root / 'level'
        (project / 'deep').mkdir(parents=True)
        (project / config.PROJECT_FILE).write_text('game = "../Ballance"\n', encoding='utf-8')

        values = config.resolved(project / 'deep')
        self.assertEqual(values['nmo'], (user_nmo, 'user'))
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
        shown = str(Path('build', 'x.nmo'))
        self.assertIn(f'pack     {shown} (4 KB, 0 errors, 1 warnings)', lines)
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


class _FakeNmo:
    """Groups and texture records of a made-up level."""

    def __init__(self, groups: dict[str, list[str]], textures: list[dict]) -> None:
        self._groups = {
            name: [{'id': i, 'name': member} for i, member in enumerate(members)]
            for name, members in groups.items()
        }
        self._textures = textures

    def groups(self, path):
        return self._groups

    def data(self, *args):
        if args[:2] == ('texture', 'list'):
            return {'textures': self._textures}
        if args[:2] == ('texture', 'show'):
            texture = next(t for t in self._textures if str(t['id']) == args[2])
            return {'slot_filenames': [texture['file']]}
        if args[:2] == ('file', 'info'):
            return {'object_count': 9}
        raise AssertionError(args)


class SummaryTests(unittest.TestCase):
    def setUp(self) -> None:
        self.tmp = tempfile.TemporaryDirectory()
        self.root = Path(self.tmp.name)
        self.level = self.root / 'level.nmo'
        self.level.write_bytes(b'x' * 2048)
        (self.root / 'game' / 'Textures').mkdir(parents=True)
        (self.root / 'game' / 'Textures' / 'Floor_Side.bmp').write_bytes(b'')

    def tearDown(self) -> None:
        self.tmp.cleanup()

    def _summary(self, **changes):
        groups = {
            'Sector_01': ['P_Extra_Point_01', 'P_Box_01'],
            'Sector_02': ['P_Trafo_Stone_01'],
            'P_Extra_Point': ['P_Extra_Point_01'],
            'P_Box': ['P_Box_01', 'P_Box_02'],
            'P_Trafo_Stone': ['P_Trafo_Stone_01'],
            'PS_Levelstart': ['PS_FourFlames_01'],
            'PE_Levelende': ['PE_Balloon_01'],
            'PC_Checkpoints': ['PC_TwoFlames_01'],
            'PR_Resetpoints': ['PR_Resetpoint_01', 'PR_Resetpoint_02'],
            'Phys_Floors': ['A01_Floor_01'],
        }
        groups.update(changes)
        textures = [
            {'id': 1, 'name': 'Floor_Side', 'is_external': True, 'file': 'Floor_Side.bmp'},
            {'id': 2, 'name': 'Mine', 'is_external': True, 'file': 'textures\\Mine.bmp'},
            {
                'id': 3,
                'name': 'Inside',
                'is_external': False,
                'width': 8,
                'height': 8,
                'file': None,
            },
        ]
        return level_summary(self.level, _FakeNmo(groups, textures), game=self.root / 'game')

    def test_sectors_markers_and_the_mistakes_the_game_keeps_quiet_about(self) -> None:
        summary = self._summary()
        self.assertEqual(
            [s['holds'] for s in summary['sectors']],
            [
                {'box': 1, 'extra point': 1},
                {'to stone': 1},
            ],
        )
        self.assertEqual(
            summary['markers'],
            {
                'start': 1,
                'checkpoints': 1,
                'reset_points': 2,
                'balloon': 1,
            },
        )
        self.assertEqual(summary['textures']['embedded'], 1)
        self.assertEqual(summary['textures']['missing_in_game'], ['textures\\Mine.bmp'])
        problems = summary['problems']
        self.assertEqual(len(problems), 2, problems)
        self.assertIn('1 elements in no sector', problems[0])
        self.assertIn('P_Box_02', problems[0])
        self.assertIn('Mine.bmp', problems[1])

    def test_marker_counts_must_fit_the_sectors(self) -> None:
        problems = self._summary(
            PC_Checkpoints=[],
            PR_Resetpoints=['PR_Resetpoint_01'],
            P_Box=['P_Box_01'],
            Sector_03=['P_Extra_Point_01'],
        )['problems']
        self.assertIn('0 checkpoints for 3 sectors (one between each two)', problems)
        self.assertIn('1 reset points for 3 sectors (one each)', problems)


class EditArgumentTests(unittest.TestCase):
    def test_edits_keep_the_order_given(self) -> None:
        parser = cli.build_parser()
        args = parser.parse_args(
            [
                'edit',
                '3',
                '-o',
                'x.nmo',
                '--move',
                'A=1,2,3',
                '--rename',
                'A=B',
                '--delete',
                'C',
                '--sector',
                'B=2',
            ]
        )
        self.assertEqual(
            args.ops, [('move', 'A=1,2,3'), ('rename', 'A=B'), ('delete', 'C'), ('sector', 'B=2')]
        )

    def test_object_references_name_one_object(self) -> None:
        objects = [
            {'id': 1, 'name': 'P_Box_01', 'class_name': 'CK3dObject'},
            {'id': 2, 'name': 'Twin', 'class_name': 'CK3dObject'},
            {'id': 3, 'name': 'Twin', 'class_name': 'CKMesh'},
        ]
        self.assertEqual(studio._object_id(objects, 'P_Box_01'), 1)
        self.assertEqual(studio._object_id(objects, '#3'), 3)
        with self.assertRaisesRegex(ValueError, 'did you mean P_Box_01'):
            studio._object_id(objects, 'P_Bx_01')
        with self.assertRaisesRegex(ValueError, '2 objects are named'):
            studio._object_id(objects, 'Twin')


def _live() -> tuple[Path, Path] | None:
    cli_path, game = os.environ.get('NMO_TEST_CLI'), os.environ.get('BALLANCE_GAME_DIR')
    if not cli_path or not game:
        return None
    return Path(cli_path), Path(game)


@unittest.skipUnless(_live(), 'Set NMO_TEST_CLI and BALLANCE_GAME_DIR for live level tools')
class LiveLevelToolTests(unittest.TestCase):
    def setUp(self) -> None:
        self.cli_path, self.game = _live()
        self.nmo = Nmo(str(self.cli_path))
        self.tmp = tempfile.TemporaryDirectory()
        self.root = Path(self.tmp.name)
        self.level = self.game / '3D Entities' / 'Level' / 'Level_03.NMO'

    def tearDown(self) -> None:
        self.tmp.cleanup()

    def test_an_original_level_has_no_problems(self) -> None:
        summary = level_summary(self.level, self.nmo, game=self.game)
        self.assertEqual(summary['problems'], [])
        self.assertEqual(len(summary['sectors']), 5)

    def test_edits_land_in_order_and_a_lost_checkpoint_is_a_problem(self) -> None:
        out = self.root / 'edited.nmo'
        done = studio.edit_level(
            self.level,
            self.nmo,
            [
                ('rename', 'P_Box_01=P_Box_99'),
                ('move', 'P_Box_99=1,2,3'),
                ('sector', 'P_Extra_Life_01=5'),
                ('delete', 'PC_TwoFlames_02'),
            ],
            out,
        )
        self.assertEqual(len(done), 4)
        shown = self.nmo.data('entity', 'show', '--name', 'P_Box_99', str(out))
        self.assertEqual(shown['position'], [1.0, 2.0, 3.0])
        summary = level_summary(out, self.nmo, game=self.game)
        self.assertEqual(summary['sectors'][4]['holds'].get('extra life'), 2)
        self.assertIn('3 checkpoints for 5 sectors (one between each two)', summary['problems'])

        said = io.StringIO()
        with redirect_stdout(said):
            code = cli.main(
                ['compare', str(self.level), str(out), '--nmo', str(self.cli_path), '--json']
            )
        self.assertEqual(code, 1)
        objects = json.loads(said.getvalue())['changes']['objects']
        found = {item['name']: item['changes'] for item in objects}
        self.assertEqual(set(found['P_Box_99']), {'added'})  # renamed and moved: a new box
        self.assertEqual(set(found['P_Box_01']), {'removed'})
        self.assertEqual(found['P_Extra_Life_01'], {'regrouped': 'out of sector 1, into sector 5'})
        self.assertEqual(set(found['PC_TwoFlames_02']), {'removed'})

    def test_a_replaced_texture_exports_as_the_image_given(self) -> None:
        from PIL import Image

        image = self.root / 'red.png'
        Image.new('RGB', (16, 16), (255, 0, 0)).save(image)
        out = studio.replace_textures(
            self.level, self.nmo, {'Floor_Side': image}, self.root / 'r.nmo'
        )
        exported = studio.export_textures(out, self.nmo, self.root / 'png', self.game)
        self.assertTrue(all(item['png'] for item in exported))
        with Image.open(self.root / 'png' / 'Floor_Side.png') as png:
            self.assertEqual(png.convert('RGB').getpixel((3, 3)), (255, 0, 0))


class PlayerTests(unittest.TestCase):
    @unittest.skipIf(os.name == 'nt', 'POSIX process groups')
    def test_stopping_a_player_closes_what_it_started(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            pid_file = Path(tmp) / 'child.pid'
            # like `ballance play`: a parent whose child (the nmo window) outlives a plain terminate
            script = (
                'import subprocess, sys, time\n'
                "child = subprocess.Popen([sys.executable, '-c', 'import time; time.sleep(60)'])\n"
                f'open({str(pid_file)!r}, "w").write(str(child.pid))\n'
                'time.sleep(60)\n'
            )
            player = studio.start_player([sys.executable, '-c', script])
            for _ in range(100):
                if pid_file.is_file() and pid_file.read_text(encoding='utf-8'):
                    break
                time.sleep(0.05)
            child = int(pid_file.read_text(encoding='utf-8'))
            studio.stop_player(player)
            self.assertIsNotNone(player.poll())
            for _ in range(100):
                try:
                    os.kill(child, 0)
                except ProcessLookupError:
                    break
                time.sleep(0.05)
            else:
                os.kill(child, 9)
                self.fail('the window process outlived stop_player')
        studio.stop_player(None)  # nothing to stop


if __name__ == '__main__':
    unittest.main()
