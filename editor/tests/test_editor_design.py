"""Route Studio visual design, history and native rewind."""

import os
from pathlib import Path
import tempfile
import unittest

import support  # noqa: F401
from test_editor import ROUTE
from ballance.core import project
from ballance.core.nmo import Nmo
from ballance_editor.design import change, overview
from ballance_editor.session import Session, read
from ballance_editor.server import local_play_action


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


class DesignTests(unittest.TestCase):
    def make(self, route, live=False):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        root = Path(tmp.name)
        project.write_json(root / 'source.json', route)
        s = Session(
            root / 'source.json',
            root / 'draft',
            Path(os.environ['BALLANCE_ELEMENTS_DIR']) if live else None,
            Nmo(os.environ['NMO'] if live else 'nmo'),
            Path(os.environ['BALLANCE']) if live else None,
        )
        self.addCleanup(s.local_play.close)
        s.prepare()
        return s

    def test_relative_asset_survives_draft_rebuild(self):
        from ballance.kit.sculpt import SculptMesh

        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            mesh = SculptMesh()
            mesh.box('TowerRoof_Brim', (0, 0, 0), (1, 1, 1))
            mesh.write(root / 'beacon.obj')
            route = dict(
                example(), props=[dict(name='Beacon', obj='beacon.obj', position=[20, 12, 18])]
            )
            project.write_json(root / 'route.json', route)
            session = Session(root / 'route.json', root / 'draft', None, Nmo('nmo'))
            session.prepare()
            self.assertIsNone(session.edit_error)
            result = session.edit(
                'connect', None, session.revision(), dict(source='B', target='A', edge_id='WayHome')
            )
            self.assertIsNone(result['document_error'])
            self.assertIn('Beacon', overview(session)['objects'])

    def test_road_history(self):
        s = self.make(example())
        data = overview(s)
        self.assertEqual(len(data['areas']), 4)
        original = s.revision()
        spec = dict(source='B', target='A', edge_id='Return')
        draft, report = change(s.route, 'connect', spec)
        self.assertAlmostEqual(report['length'], 99.84)
        self.assertEqual(s.revision(), original)
        state = s.edit('connect', None, original, spec)
        self.assertFalse(state['document_error'])
        self.assertEqual(s.route, draft)
        self.assertEqual(len(overview(s)['branches']), 1)
        with self.assertRaisesRegex(ValueError, 'Draft changed'):
            s.edit('connect', None, original, spec)
        s.edit('undo', None, s.revision())
        self.assertEqual(s.route, example())
        s.edit('redo', None, s.revision())
        self.assertEqual(s.route, draft)
        self.assertEqual(read(s.source), example())

    def test_logic_and_latch_preserve_others(self):
        other = {'kind': 'bob', 'id': 'Lift'}
        route = dict(example(), scripts={'items': [other], 'dispatcher_name': 'Owner'})
        latch = dict(
            kind='latch',
            id='Key',
            sensors=[dict(body='Ball_Wood', socket='West', radius=2)],
            moves=[{'target': 'Door', 'from': [0, 0, 0], 'to': [0, -6, 0]}],
        )
        draft, _ = change(route, 'save_latch', latch)
        self.assertEqual(draft['scripts']['items'], [other, latch])
        with self.assertRaises(ValueError):
            change(draft, 'save_latch', dict(latch, id='Lift'))
        self.assertEqual(change(draft, 'remove_latch', latch)[0], route)
        graph = dict(
            regions={'A': 1, 'B': 2},
            start='A',
            finish=['B'],
            edges=[{'id': 'cross', 'from': 'A', 'to': 'B'}],
        )
        self.assertEqual(change(route, 'progression', graph)[1]['status'], 'passed')
        _, bad = change(route, 'progression', dict(graph, start='B', finish=['A']))
        self.assertEqual(bad['trapped_states'], 1)

    @unittest.skipUnless(
        all(os.getenv(k) for k in ('BALLANCE', 'BALLANCE_ELEMENTS_DIR', 'NMO')),
        'Requires local game, elements and nmo',
    )
    def test_checkpoint_branch(self):
        s = self.make(ROUTE, live=True)

        def call(action, **fields):
            return local_play_action(s, dict(action=action, revision=s.revision(), **fields))

        start = call('start', sector=1, checkpoint=True, rewind=True)
        if not start['rewind']:
            self.skipTest('No checkpoint backend')
        token = start['session']
        split = call('step', session=token, frames=22, keys=1)
        save = call('save', session=token)
        self.assertEqual(save['nodes'], [dict(id=1, frame=0), dict(id=2, frame=22)])
        left = call('step', session=token, frames=40, keys=4)
        for bad in (0, True, 3):
            with self.assertRaisesRegex(ValueError, 'Unknown checkpoint'):
                call('restore', session=token, node=bad)
        self.assertEqual(call('restore', session=token, node=2)['ball'], split['ball'])
        right = call('step', session=token, frames=40, keys=8)
        self.assertNotEqual(right['ball'], left['ball'])
        call('restore', session=token, node=2)
        replay = call('step', session=token, frames=40, keys=4)
        self.assertEqual(replay['ball'], left['ball'])
        self.assertEqual(call('restore', session=token, node=1)['ball'], start['ball'])
