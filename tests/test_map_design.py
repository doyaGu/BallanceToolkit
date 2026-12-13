"""Small synthetic scenes exercise the same checks used on authored levels."""

import json
import os
import re
import unittest
from pathlib import Path
from tempfile import TemporaryDirectory

from ballance.core.obj import Triangle, read_obj
from ballance.core.shadow import xz_poly_area
from ballance.extract.scene import SceneObject, load_project
from ballance.extract.surfaces import inspect_surfaces
from ballance.extract.release import pack_release
from ballance.kit.joints import transition, project_marking
from ballance.route.build import build
from ballance.route.progression import analyze_progression
from test_phase4_scripts_and_elevators import _live_env_ready, _nmo, _run_steered_ivp


def puzzle(mode='collect'):
    def box(name, x, y, z, **fields):
        return dict(
            name=name,
            position=[x, y, z],
            clearance='allow',
            parts=[{'box': {'center': [0, 0, 0], 'half': [1, 1, 1], 'material': 'Floor_Side'}}],
            **fields,
        )

    return dict(
        schema_version=1,
        sectors=[[{'road': 30}], [{'road': 30}]],
        props=[
            box('Load', 0, 10, 20),
            box('West', 0, 10, 21),
            box('East', 0, 10, 19),
            box('Door', 3, 8, 20),
            box('Bridge', 8, 8, 20, shadow='deck'),
            box('Storey', 25, 8, 20, collision='floor', shadow='layered'),
        ],
        scripts=[
            dict(
                kind='latch',
                id='Dock',
                mode=mode,
                duration_ms=300,
                sensors=[dict(body='Load', socket=k, radius=1.5) for k in ('West', 'East')],
                moves=[
                    {'target': 'Door', 'from': [3, 8, 20], 'to': [3, 4, 20], 'solid': 'before'},
                    {'target': 'Bridge', 'from': [8, 8, 20], 'to': [8, 4, 20], 'solid': 'after'},
                ],
            )
        ],
        surface_checks=dict(receivers=['Bridge', 'Storey_View000'], solids=['Storey']),
    )


class TestDesign(unittest.TestCase):
    def test_surface_and_latch(self):
        with TemporaryDirectory() as tmp:
            out = Path(tmp) / 'project'
            for mode in ('any', 'sequence', 'all', 'collect'):
                route = puzzle(mode)
                build(route, out, None, 'Lock')
                scene = load_project(out, hidden=True)
                result = inspect_surfaces(scene, route['surface_checks'])
                self.assertEqual(result['findings'], [])
                objs = {o.name: o for o in scene}
                self.assertFalse(objs['Storey'].visible)
                self.assertIn('Phys_Floors', objs['Storey'].groups)
                self.assertNotIn('Shadow', objs['Storey'].groups)
                self.assertIn('Shadow', objs['Storey_View000'].groups)
                self.assertEqual(
                    sum(len(o.triangles) for o in scene if o.name.startswith('Storey_View')), 12
                )
                schedule = json.loads((out / 'scripts.json').read_text(encoding='utf-8'))[
                    'scripts'
                ][0]
                self.assertEqual(schedule['mode'], mode)

    @unittest.skipUnless(_live_env_ready(), 'Needs native engine, elements and game')
    def test_latch_ivp(self):
        for mode, blocked, expected in [
            ('all', False, True),
            ('sequence', False, True),
            ('collect', False, True),
            ('any', True, True),
            ('collect', True, False),
            ('all', True, False),
            ('sequence', True, False),
        ]:
            with self.subTest(mode=mode, blocked=blocked):
                self.run_lock(mode, blocked, expected)

    def run_lock(self, mode, blocked, expected):
        with TemporaryDirectory() as tmp:
            root = Path(tmp)
            project = root / 'project'
            route = puzzle(mode)
            if blocked:
                route['props'][1]['position'][2] += 8
            nmo = _nmo()
            game = Path(os.environ.get('BALLANCE_GAME_DIR') or os.environ['BALLANCE'])
            build(
                route,
                project,
                Path(os.environ['BALLANCE_ELEMENTS_DIR']),
                'Latch',
                nmo=nmo,
                game=game,
            )
            level = root / 'latch.nmo'
            pack_release(project, level, nmo)
            _run_steered_ivp(
                level,
                ball='Wood',
                sector=1,
                steer_spec='15,0;30,0@360',
                frames=700,
                physics_log=root / 'physics.csv',
                steer_log=root / 'steer.csv',
                run_log=root / 'run.log',
                nmo=nmo,
                game_dir=game,
            )
            log = (root / 'run.log').read_text(encoding='utf-8')
            events = re.findall(r'\[(\d+)\].*?sends "(Dock_\w+)" to Script_Dispatcher', log)
            self.assertNotIn('make_triangles:calc_triangle_representation: Cannot convert', log)
            if not expected:
                self.assertEqual(events, [])
                return
            self.assertEqual([name for _, name in events], ['Dock_Engaged', 'Dock_Locked'])
            self.assertGreater(int(events[1][0]), int(events[0][0]))

    def test_traps_and_shortcuts(self):
        spec = dict(
            regions=dict(hub=1, west=2, east=3, exit=4),
            start='hub',
            finish=['exit'],
            flags=['w', 'e'],
            edges=[
                {'id': 'west', 'from': 'hub', 'to': 'west', 'set': ['w'], 'both': True},
                {'id': 'east', 'from': 'hub', 'to': 'east', 'set': ['e'], 'both': True},
                {'id': 'door', 'from': 'hub', 'to': 'exit', 'needs': ['e', 'w']},
            ],
        )
        report = analyze_progression(spec)
        self.assertEqual(report['status'], 'passed')
        self.assertEqual(len(report['shortest']), 5)
        self.assertEqual(analyze_progression(spec, limit=2)['status'], 'unavailable')
        spec['regions']['pit'] = 3
        spec['edges'].append({'id': 'mistake', 'from': 'hub', 'to': 'pit', 'excludes': ['w']})
        report = analyze_progression(spec)
        self.assertTrue(report['finishes'])
        self.assertEqual(report['examples'][0]['path'], ['mistake'])
        self.assertEqual(report['status'], 'failed')

    def test_arbitrary_port_and_dock(self):
        with TemporaryDirectory() as tmp:

            def obj(name, a, b, at):
                path = Path(tmp) / 'floor.obj'
                transition(a, b).write(path)
                return SceneObject(name, ['Phys_Floors', 'Shadow'], read_obj(path), at)

            center = [(0, 1, 0), (3, 2, 3)]
            floor = obj('bank', [(-3, 0, 1), (1, 1, 5)], center, (0, 0, 0))
            deck = obj('deck', [(0, 6, 0), (3, 7, 3)], [(3, 6, -2), (4, 7, 0)], (0, 5, 0))
            joint = dict(left='bank', right='deck', start=center[0], end=center[1])
            spec = dict(joints=[joint], solids=['bank', 'deck'])
            self.assertEqual(inspect_surfaces([floor, deck], spec)['status'], 'failed')
            joint['positions'] = dict(deck=[0, 0, 0])
            self.assertEqual(inspect_surfaces([floor, deck], spec)['findings'], [])
            joint['positions']['deck'][1] = 0.001
            self.assertEqual(inspect_surfaces([floor, deck], spec)['status'], 'failed')

    def test_marking_clipped_to_slope(self):
        tri = Triangle('Gold', [(0, 0, 0), (0, 0, 2), (2, 0, 0)], [(0, 0), (0, 1), (1, 0)], None)
        floor = Triangle('Stone', [(0, 0, 0), (0, 0, 1), (1, 0.1, 0)], None, None)
        mesh = project_marking([tri], [floor])
        with TemporaryDirectory() as tmp:
            path = Path(tmp) / 'mark.obj'
            mesh.write(path)
            result = read_obj(path)
        self.assertEqual(len(result), 1)
        self.assertAlmostEqual(xz_poly_area([(x, z) for x, _, z in result[0].points]), 0.5)
        for (x, y, z), (u, v) in zip(result[0].points, result[0].uvs):
            self.assertAlmostEqual(y, 0.016 + 0.1 * x)
            self.assertAlmostEqual(x / 2, u)
            self.assertAlmostEqual(z / 2, v)

    def test_trace_comparison_and_gaps(self):
        from ballance.verify.pacing import inspect_trace

        with TemporaryDirectory() as tmp:
            run = Path(tmp)
            text = 'frame,x,y,z,up,down,left,right,object_name\n'
            text += ''.join(f'{i},{i},0,0,1,0,0,0,Ball_Wood\n' for i in [1, 2, 3, 4, 5, 7, 8, 9])
            (run / 'steer.csv').write_text(text, encoding='utf-8')
            (run / 'result.json').write_text(
                json.dumps({'signals': [[4, '</script>']]}), encoding='utf-8'
            )
            compare = run / 'reference.csv'
            compare.write_text(text.replace('5,5,', '5,7,'), encoding='utf-8')
            html = run / 'trace.html'
            r = inspect_trace(run, compare=compare, minimum=1, frame_ms=1000, html=html)
            self.assertEqual(r['trace_gaps'], 1)
            self.assertEqual(r['comparison']['first_divergence']['frame'], 5)
            self.assertEqual([(s['start'], s['end']) for s in r['spans']], [(1, 3), (7, 9), (4, 5)])
            self.assertEqual(html.read_text(encoding='utf-8').count('</script>'), 1)
            with self.assertRaises(FileExistsError):
                inspect_trace(run, html=html)
            compare.write_text(text.replace('5,5,', '5,nan,'), encoding='utf-8')
            with self.assertRaises(ValueError):
                inspect_trace(compare)

    def test_history_requires_verified_archive(self):
        import zipfile
        from unittest.mock import patch
        from ballance.core.history import compact_history

        with TemporaryDirectory() as tmp:
            root = Path(tmp)
            project = root / 'project'
            for n in range(3):
                build(puzzle(), project, None, f'Generation {n}')
            old = project / '.history'
            (old / 'private').mkdir()
            (old / 'private' / 'x').write_text('keep', encoding='utf-8')
            summary = compact_history(project, keep=1)
            self.assertEqual(len(summary['selected']), 1)
            name = summary['selected'][0]
            old_manifest = (old / name / 'manifest.json').read_bytes()
            with self.assertRaises(ValueError):
                compact_history(project, keep=0, prune=True)
            with self.assertRaises(ValueError):
                compact_history(project, keep=0, prune=True, archive=old / 'unsafe.zip')
            with patch('ballance.core.history._verify', side_effect=ValueError('bad copy')):
                with self.assertRaises(ValueError):
                    compact_history(project, keep=1, archive=root / 'bad.zip', prune=True)
            self.assertTrue((old / name).exists())
            path = root / 'ok.zip'
            result = compact_history(project, keep=1, archive=path, prune=True)
            self.assertEqual(result['pruned'], 1)
            self.assertFalse((old / name).exists())
            self.assertEqual((old / 'private' / 'x').read_text(encoding='utf-8'), 'keep')
            with zipfile.ZipFile(path) as z:
                self.assertEqual(z.read(f'.history/{name}/manifest.json'), old_manifest)

    def test_broken_view_and_bad_scripts(self):
        with TemporaryDirectory() as tmp:
            out = Path(tmp) / 'project'
            route = puzzle()
            build(route, out, None, 'Lock')
            scene = load_project(out, hidden=True)
            view = next(o for o in scene if o.name == 'Storey_View000')
            view.triangles.pop()
            result = inspect_surfaces(scene, props=route['props'])
            self.assertIn('changed_surface', [f['kind'] for f in result['findings']])
            route['scripts'][0]['sensors'][0]['socket'] = 'Missing'
            with self.assertRaisesRegex(ValueError, 'unknown sensor'):
                build(route, out, None, 'Lock')
            self.assertTrue((out / 'manifest.json').is_file())
            route = puzzle()
            route['scripts'][0]['moves'][0]['target'] = 'Storey'
            with self.assertRaisesRegex(ValueError, 'collision=none'):
                build(route, out, None, 'Lock')

    def test_port_detects_interior_gap(self):
        def top(x1, x2, sign):
            a, b = (x1, 0, 0), (x2, 0, 0)
            if sign > 0:
                a, b = b, a
            return Triangle('Floor_Top_Flat', [a, b, (x1, 0, sign)], None, None)

        bank = SceneObject('a', [], [top(0, 10, 1)], (0, 0, 0))
        deck = SceneObject('b', [], [top(0, 4, -1), top(4.01, 10, -1)], (0, 0, 0))
        joint = dict(start=[0, 0, 0], end=[10, 0, 0], left='a', right='b')
        r = inspect_surfaces([bank, deck], dict(joints=[joint]))
        self.assertEqual(len(r['findings']), 1)
        self.assertAlmostEqual(r['findings'][0]['gap'], 0.01)

    def test_obstacle_halfway_between_stops(self):
        with TemporaryDirectory() as tmp:
            out = Path(tmp) / 'project'
            build(puzzle(), out, None, 'Lock')
            scene = load_project(out, hidden=True)
            sweep = dict(target='Door', to=[15, 8, 20], avoid=['Bridge'])
            report = inspect_surfaces(scene, dict(sweeps=[sweep]))
            self.assertEqual(report['findings'][0]['at'], (6, 8, 20))
            sweep['to'] = [15, 8, 40]
            self.assertEqual(inspect_surfaces(scene, dict(sweeps=[sweep]))['status'], 'passed')

    def test_camera_trace_centres_and_map_identity(self):
        from ballance.verify.pacing import camera_samples, inspect_trace
        from ballance.game.measures import BALL_RADIUS

        with TemporaryDirectory() as tmp:
            run = Path(tmp)
            level = run / 'test.nmo'
            level.write_bytes(b'test')
            text = 'frame,x,y,z,up,down,left,right,object_name\n'
            text += ''.join(f'{i},{i},3,0,1,0,0,0,Ball_Wood\n' for i in [1, 2, 4, 5])
            (run / 'steer.csv').write_text(text, encoding='utf-8')
            samples = camera_samples(run, level, 0.25)
            self.assertAlmostEqual(samples[0].position[1], 3 - BALL_RADIUS)
            self.assertNotEqual(samples[1].chain_id, samples[2].chain_id)
            self.assertEqual(samples[0].heading, (1, 0))
            result = inspect_trace(run, camera_scene=[], camera_level=level, step=0.25)
            self.assertEqual(result['camera']['samples_tested'], 4)
            (run / 'result.json').write_text('{"map_sha256":"stale"}', encoding='utf-8')
            with self.assertRaisesRegex(ValueError, 'SHA-256'):
                camera_samples(run, level, 0.25)

    def test_cli_puzzle_and_audit(self):
        from ballance.cli import main
        from contextlib import redirect_stdout
        import io

        with TemporaryDirectory() as tmp:
            p = Path(tmp) / 'route.json'
            spec = {
                'regions': {'a': 1, 'b': 2},
                'start': 'a',
                'finish': ['b'],
                'edges': [{'id': 'go', 'from': 'a', 'to': 'b'}],
            }
            p.write_text(json.dumps({'progression': spec}), encoding='utf-8')
            buf = io.StringIO()
            with redirect_stdout(buf):
                self.assertEqual(main(['audit', str(p), '--json']), 0)
            self.assertEqual(json.loads(buf.getvalue())['progression']['shortest'], ['go'])

    def test_implicit_receiver_is_advisory_but_explicit_is_required(self):
        top = Triangle('Floor_Top_Flat', [(0, 0, 0), (0, 0, 1), (1, 0, 0)], None, None)
        floor = SceneObject('Bridge', ['Phys_Floors'], [top], (0, 0, 0))
        wall = SceneObject('A03_Wall_02', ['Phys_Floors'], [top], (0, 0, 0))
        r = inspect_surfaces([floor, wall])
        self.assertEqual(r['status'], 'review')
        self.assertEqual([item['object'] for item in r['findings']], ['Bridge'])
        r = inspect_surfaces([floor, wall], {'receivers': ['A03_Wall_02']})
        self.assertEqual(r['status'], 'failed')
