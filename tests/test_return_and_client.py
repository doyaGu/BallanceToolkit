"""Regression coverage for checkpoint-preserving links and isolated Player runs."""

from contextlib import redirect_stdout
from copy import deepcopy
import io
import json
import os
from pathlib import Path
import subprocess
import tempfile
import unittest
from unittest.mock import Mock, patch

from ballance.cli import main
from ballance.plan.returns import plan_return
from ballance.route.layout import Layout
from ballance.verify.player import player_smoke, stage_player


def example():
    return {
        'sectors': [
            [
                {'road': 20},
                {'area': [15, 15], 'name': 'A'},
                {'road': 40},
                {'area': [15, 15], 'exit': 'left'},
                {'road': 40},
            ],
            [
                {'road': 40},
                {'area': [15, 15], 'exit': 'left'},
                {'road': 40},
                {'area': [15, 15], 'name': 'B'},
                {'road': 20},
            ],
        ]
    }


class ExtensionTests(unittest.TestCase):
    def test_explicit_modules_register_once_and_load_siblings_lazily(self):
        import sys
        from ballance.core.extensions import load_extensions

        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            source = root / 'test_registered_adapter.py'
            sibling = root / 'test_deferred_helper.py'
            source.write_text(
                'def get():\n    from test_deferred_helper import answer\n    return answer\n',
                encoding='utf-8',
            )
            sibling.write_text('answer = 42', encoding='utf-8')
            try:
                load_extensions([source])
                module = sys.modules[source.stem]
                load_extensions([source])
                self.assertIs(sys.modules[source.stem], module)
                self.assertEqual(module.get(), 42)
                collision = root / 'sys.py'
                collision.write_text('raise RuntimeError()', encoding='utf-8')
                with self.assertRaisesRegex(ValueError, 'conflicts'):
                    load_extensions([collision])
            finally:
                sys.modules.pop(source.stem, None)
                sys.modules.pop(sibling.stem, None)
                if str(root.resolve()) in sys.path:
                    sys.path.remove(str(root.resolve()))


class ReturnTests(unittest.TestCase):
    def test_lateral_offset_and_elevation(self):
        route = example()
        route['sectors'][1][0]['drop'] = 5
        route['sectors'][1][2]['road'] = 50
        original = deepcopy(route)
        draft, report = plan_return(route, 'B', 'A', edge_id='Loop')
        self.assertEqual(original, route)
        self.assertAlmostEqual(report['points'][0][1], -5)
        self.assertAlmostEqual(report['points'][-1][1], 0)
        before, after = Layout(route), Layout(draft)
        self.assertEqual(before.checkpoints, after.checkpoints)
        self.assertEqual(before.points, after.points)
        self.assertEqual(after.branch_records[0]['to_sector'], 1)
        branch = draft['sectors'][1][3]['branches'][0]
        branch.pop('cross_sector')
        with self.assertRaisesRegex(ValueError, 'forbids cross-sector'):
            Layout(draft)
        branch.update(cross_sector=True, take=True)
        with self.assertRaisesRegex(ValueError, 'optional static'):
            Layout(draft)

    def test_obstacle_and_budget(self):
        route = example()
        route['props'] = [
            dict(name='Block', position=[-39.89, 0, -57], parts=[dict(box=dict(half=[5, 5, 5]))])
        ]
        options = dict(edge_id='Loop', side='left', target_side='left')
        with self.assertRaisesRegex(ValueError, 'budget_exhausted'):
            plan_return(route, 'B', 'A', max_expansions=1, **options)
        draft, report = plan_return(route, 'B', 'A', **options)
        self.assertGreater(report['length'], 110)
        self.assertEqual(plan_return(route, 'B', 'A', **options), (draft, report))
        with self.assertRaisesRegex(ValueError, 'later'):
            plan_return(route, 'A', 'B', **options)
        with self.assertRaisesRegex(ValueError, 'Duplicate'):
            plan_return(draft, 'B', 'A', **options)

    def test_checkpoint_on_bend_not_chord(self):
        from ballance.route.witness import scan_proximity_hazards

        route = example()
        route['schema_version'] = 0
        route['props'] = [
            dict(name='Block', position=[-39.89, 0, -57], parts=[dict(box=dict(half=[5, 5, 5]))])
        ]
        draft, report = plan_return(route, 'B', 'A', edge_id='Bend')
        layout = Layout(draft)
        bend = max(report['points'], key=lambda p: abs(p[0] + 39.89))
        layout.checkpoints[0] = (bend, (0, -1))
        hazards = scan_proximity_hazards(layout)['hazards']
        self.assertTrue(any(h['owner'] == 'Bend' for h in hazards))
        layout.branch_records[0]['pieces'][0].pop('centreline')
        self.assertFalse(scan_proximity_hazards(layout)['hazards'])

    def test_cli_preview_and_exclusive_output(self):
        with tempfile.TemporaryDirectory() as folder:
            source, out = Path(folder) / 'input.json', Path(folder) / 'new.json'
            source.write_text(json.dumps(example()), encoding='utf-8')
            args = ['connect', str(source), '--from', 'B', '--to', 'A', '--id', 'Loop']
            with redirect_stdout(io.StringIO()) as log:
                self.assertEqual(main(args), 0)
                self.assertAlmostEqual(json.loads(log.getvalue())['length'], 99.84)
                self.assertFalse(out.exists())
                self.assertEqual(main(args + ['--out', str(out)]), 0)
            self.assertEqual(json.loads(source.read_text(encoding='utf-8')), example())
            self.assertEqual(
                len(Layout(json.loads(out.read_text(encoding='utf-8'))).branch_records), 1
            )
            with self.assertRaises(FileExistsError):
                from ballance.cli import build_parser

                parsed = build_parser().parse_args(args + ['--out', str(source)])
                parsed._handler(parsed)


class PlayerTests(unittest.TestCase):
    def setUp(self):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.base = Path(tmp.name)
        self.game = self.base / 'Game'
        self.level = self.base / 'Test.nmo'
        self.level.write_bytes(b'test')
        for name in (
            '3D Entities/Level/Level_01.NMO',
            '3D Entities/Gameplay.nmo',
            'Bin/Player.exe',
            'Bin/Player.exe.orig',
            'base.cmo',
            'ModLoader/plugin.dll',
            'BuildingBlocks/Extra.dll',
            'Bin/errorPlayer.csv',
            'save.dat',
        ):
            p = self.game / name
            p.parent.mkdir(parents=True, exist_ok=True)
            p.write_bytes(name.encode())

    def test_isolated_copy(self):
        stage = self.base / 'copy'
        report = stage_player(self.game, self.level, stage, original=True)
        self.assertEqual(report['startup'], 'original menu')
        self.assertEqual((stage / 'Bin/Player.exe').read_bytes(), b'Bin/Player.exe.orig')
        target = Path('3D Entities/Level/Level_01.NMO')
        self.assertEqual((stage / target).read_bytes(), b'test')
        self.assertEqual((self.game / target).read_bytes(), target.as_posix().encode())
        for name in ('ModLoader', 'BuildingBlocks/Extra.dll', 'Bin/errorPlayer.csv', 'save.dat'):
            self.assertFalse((stage / name).exists())
        with self.assertRaises(ValueError):
            stage_player(self.game, self.level, self.game / 'copy')

    def test_survival_is_not_a_pass(self):
        def popen(*args, cwd, **kwargs):
            if error:
                (cwd.parent / 'errorPlayer.csv').write_text(
                    'Player,Game,init(),Exception,12:34', encoding='utf-8'
                )
            proc = Mock()
            proc.wait.side_effect = [subprocess.TimeoutExpired('player', 1), 0]
            proc.poll.return_value = None
            return proc

        with (
            patch('ballance.verify.player.subprocess.Popen', side_effect=popen),
            patch('ballance.verify.player.subprocess.run'),
            patch('ballance.verify.player.shutil.which', return_value=None),
        ):
            for error in (False, True):
                result = player_smoke(self.game, self.level, Mock(), wine='wine', seconds=1)
                self.assertEqual(result['status'], 'failed' if error else 'review')
                self.assertTrue(result['survived'])

    def test_ballanced_isolated_game_and_loader(self):
        from ballance.verify.player import stage_ballanced

        root = self.base / 'runtime'
        for name in (
            'Bin/Player.exe' if os.name == 'nt' else 'Bin/Player',
            'Bin/Player.ini',
            'Bin/Player.log',
            'Bin/libCK2.dylib',
            'BuildingBlocks/libAngelScript.dylib',
            'Managers/libBMLPlus.dylib',
            'Plugins/libImage.dylib',
            'RenderEngines/libRenderer.dylib',
            'ModLoader/Fonts/Font.ttf',
            'ModLoader/Mods/Camera.bmodp',
            'ModLoader/ModLoader.log',
            'ModLoader/Configs/BML.cfg',
        ):
            p = root / name
            p.parent.mkdir(parents=True, exist_ok=True)
            p.write_bytes(b'[Game]\nSkipOpening = 0\n' if name.endswith('ini') else name.encode())
        dest = self.base / 'native'
        report = stage_ballanced(self.game, self.level, root, dest)
        self.assertEqual(report['platform'], 'Ballanced + BML+')
        for name in ('3D Entities/Level/Level_01.NMO', 'base.cmo'):
            self.assertEqual((dest / name).read_bytes(), (self.game / name).read_bytes())
        self.assertEqual((dest / 'ModLoader/Maps/Toolkit.nmo').read_bytes(), b'test')
        self.assertTrue((dest / 'ModLoader/Mods/ToolkitProbe.mod.as').is_file())
        for name in (
            'ModLoader/Mods/Camera.bmodp',
            'ModLoader/ModLoader.log',
            'Bin/Player.log',
            'Bin/Player' if os.name == 'nt' else 'Bin/Player.exe',
        ):
            self.assertFalse((dest / name).exists())
        self.assertIn(b'SkipOpening = 0', (root / 'Bin/Player.ini').read_bytes())
        self.assertIn(b'SkipOpening = 1', (dest / 'Bin/Player.ini').read_bytes())
        with self.assertRaises(ValueError):
            stage_ballanced(self.game, self.level, root, root / 'copy')
        with self.assertRaisesRegex(ValueError, 'BML'):
            stage_ballanced(self.game, self.level, self.game, self.base / 'bad')

    def test_ballanced_runtime_selection(self):
        with (
            patch.dict(os.environ, BALLANCED_ROOT=str(self.base)),
            patch('ballance.verify.player.run_ballanced') as run,
            patch('ballance.verify.player.stage_player') as legacy,
        ):
            player_smoke(self.game, self.level, Mock(), direct=True)
            self.assertEqual(run.call_args.args[2], self.base)
            legacy.assert_not_called()
            with self.assertRaises(ValueError):
                player_smoke(self.game, self.level, Mock(), ballanced=self.base, original=True)

    def test_ballanced_requires_actual_level_and_ball(self):
        from ballance.verify.player import classify_ballanced

        lines = [
            '[ModLoader/INFO]: [ToolkitProbe] probe-ready',
            '[ModLoader/INFO]: [ToolkitProbe] activated Menu_Main Start',
            '[ModLoader/INFO]: [ToolkitProbe] map-command 0 0',
            '[BML/INFO]: Custom map load #1 completed: /Maps/Toolkit.nmo (level 2)',
            '[ModLoader/INFO]: On Message StartLevel',
            '[ModLoader/INFO]: On Message BallNavActive',
            '[ModLoader/INFO]: [ToolkitProbe] menus-closed',
            '[ModLoader/INFO]: [ToolkitProbe] active-ball Ball_Wood',
        ]

        def check(parts, code=None):
            return classify_ballanced('\n'.join(parts), code)

        for i in range(len(lines)):
            with self.subTest(missing=lines[i]):
                self.assertEqual(check(lines[:i] + lines[i + 1 :])['status'], 'failed')
        result = check(lines)
        self.assertEqual(result['status'], 'review')
        self.assertEqual(result['active_ball'], 'Ball_Wood')
        self.assertEqual(check(lines, 11)['status'], 'failed')
        self.assertEqual(check(lines + ['[BML/ERROR]: load failed'])['status'], 'failed')
        self.assertEqual(
            check([s.replace('Toolkit.nmo', 'Other.nmo') for s in lines])['status'], 'failed'
        )
        self.assertEqual(
            check([s.replace('level 2', 'level 8') for s in lines])['status'], 'failed'
        )
        self.assertEqual(check(lines[::-1])['status'], 'failed')

    def test_client_control_failure_remains_visible(self):
        for baseline, target, expected, code in [
            ('failed', 'review', 'failed', 1),
            ('failed', 'passed', 'failed', 1),
            ('review', 'passed', 'review', 3),
            ('passed', 'failed', 'failed', 1),
        ]:
            with (
                patch('ballance.cli._resolve_game', return_value=self.game),
                patch('ballance.cli._resolve_nmo'),
                patch(
                    'ballance.verify.player.player_smoke',
                    side_effect=[dict(status=baseline), dict(status=target)],
                ) as smoke,
                redirect_stdout(io.StringIO()) as out,
            ):
                self.assertEqual(
                    main(['client', str(self.level), '--control', '--ballanced', str(self.base)]),
                    code,
                )
                result = json.loads(out.getvalue())
                self.assertEqual(result['status'], expected)
                self.assertEqual(result['target_status'], target)
                self.assertEqual(smoke.call_args.kwargs['ballanced'], self.base)

    def test_manual_review_requires_every_observation(self):
        from ballance.verify.player import review_play

        for replies, expected in [
            ('yyyy', 'passed'),
            ('yyyn', 'failed'),
            ('yyys', 'review'),
            ('n', 'failed'),
            ('', 'review'),
        ]:
            answers = iter(replies)
            report = dict(status='review')
            review_play(report, lambda _: next(answers, ''))
            self.assertEqual(report['status'], expected)
        with self.assertRaises(ValueError):
            review_play(dict(status='failed'), lambda _: 'y')
