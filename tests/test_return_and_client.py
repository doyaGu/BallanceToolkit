"""Regression coverage for checkpoint-preserving links."""

from contextlib import redirect_stdout
from copy import deepcopy
import io
import json
from pathlib import Path
import tempfile
import unittest

from ballance.cli import main
from ballance.plan.returns import plan_return
from ballance.route.layout import Layout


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
