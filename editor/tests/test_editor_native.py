from pathlib import Path
import io
import json
import math
from hashlib import sha256
import os
import queue
import tempfile
import threading
import unittest
from unittest.mock import Mock, patch
import support  # noqa: F401 - resolve the external toolchain before application imports
from ballance_editor.local_play import FRAME_MS, LocalPlay
from ballance_editor.native import NativePreview, frame, multiply, IDENTITY
from ballance.core.nmo import Nmo, place
from ballance.game.resources import catalog
from ballance.runtime import harness


class NativePreviewTests(unittest.TestCase):
    def test_instance_frame_preserves_template_offsets(self):
        m = multiply(frame([10, 20, 30], 90), frame([2, 3, 4], 0))
        for got, want in zip(place(m, (1, 0, 0)), (14, 23, 27)):
            self.assertAlmostEqual(got, want)
        self.assertEqual(multiply(IDENTITY, m), m)

    def test_recorded_poses_preserve_gaps_and_reject_stale_evidence(self):
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            p = NativePreview(None, None, root / 'cache')
            report = {
                'checks': {
                    'mechanism_motion': {
                        'bodies': [
                            {
                                'mechanism': 'a',
                                'body': 'bridge',
                                'runtime_ids': ['5'],
                                'active_ranges': [[1, 3], [20, 22]],
                                'first_displaced_frame': 2,
                            }
                        ]
                    },
                    'play': {'finished_frame': 22},
                },
                'evidence': {'parameters': {'frame_ms': '16.667'}},
            }
            (root / 'full-validation.json').write_text(json.dumps(report), encoding='utf-8')
            rows = ['frame,id,name,' + ','.join('m' + str(i) for i in range(16))]
            for f in [1, 2, 3, 20, 21, 22]:
                rows.append(f'{f},5,bridge,' + ','.join(map(str, frame([f, 0, 0], 0))))
            (root / 'physics.csv').write_text('\n'.join(rows), encoding='utf-8')
            report['checks']['mechanism_motion']['trace_sha256'] = sha256(
                (root / 'physics.csv').read_bytes()
            ).hexdigest()
            (root / 'full-validation.json').write_text(json.dumps(report), encoding='utf-8')
            with patch(
                'ballance_editor.native.evidence.inspect', return_value={'status': 'current'}
            ):
                result = p.motion(root)
                t = result['tracks']['a/bridge']
                self.assertEqual([x[0] for x in t['samples']], [1, 3, 20, 22])
                self.assertEqual(t['active_ranges'], [[1, 3], [20, 22]])
                (root / 'physics.csv').write_text(
                    (root / 'physics.csv').read_text(encoding='utf-8') + '\n', encoding='utf-8'
                )
                self.assertFalse(p.motion(root)['available'])
            with patch('ballance_editor.native.evidence.inspect', return_value={'status': 'stale'}):
                self.assertFalse(p.motion(root)['available'])

    @unittest.skipUnless(
        os.environ.get('BALLANCE') and os.environ.get('NMO_TEST_CLI'), 'native game assets required'
    )
    def test_scene_replaces_markers_without_removing_native_floor_components(self):
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            spec = catalog()['Drawbridge']
            instance = {
                'id': 'test/mechanism',
                'parent': 'test',
                'resource': 'Drawbridge',
                'sector': 2,
                'position': [50, 20, -30],
                'yaw': 90,
                'components': [
                    {'role': 'placement_marker', 'objects': ['BridgeMarker']},
                    {'role': 'surface', 'objects': ['BridgeFloor']},
                ],
            }
            (root / 'resources.json').write_text(
                json.dumps(
                    {'resources': {'Drawbridge': {'description': spec}}, 'instances': [instance]}
                ),
                encoding='utf-8',
            )
            preview = NativePreview(
                Path(os.environ['BALLANCE']), Nmo(os.environ['NMO_TEST_CLI']), root / 'cache'
            )
            objects, materials, replaced, instances = preview.scene(root)
            self.assertEqual(replaced, {'BridgeMarker'})
            self.assertEqual(
                {o['body'] for o in objects}, {'P_Modul_25_Bridge', 'P_Modul_25_Hinge'}
            )
            names = {m['name'] for m in materials}
            for o in objects:
                self.assertEqual(
                    o['matrix'], multiply(frame(instance['position'], 90), o['template_matrix'])
                )
                self.assertTrue(all(t['material'] in names for t in o['triangles']))
                self.assertEqual(o['sector'], 2)
            self.assertEqual(sum(bool(o['joint']) for o in objects), 1)

    @unittest.skipUnless(
        os.environ.get('BALLANCE') and os.environ.get('NMO_TEST_CLI'), 'native game assets required'
    )
    def test_all_native_mechanism_templates_have_render_meshes_and_materials(self):
        with tempfile.TemporaryDirectory() as tmp:
            p = NativePreview(
                Path(os.environ['BALLANCE']), Nmo(os.environ['NMO_TEST_CLI']), Path(tmp)
            )
            templates = {
                s['runtime']['template']
                for s in catalog().values()
                if s.get('category') == 'mechanism'
            }
            self.assertGreaterEqual(len(templates), 13)
            for template in templates:
                with self.subTest(template=template):
                    data = p.template(template)
                    self.assertTrue(data['objects'])
                    materials = {m['name'] for m in data['materials']}
                    for obj in data['objects']:
                        self.assertEqual(len(obj['matrix']), 16)
                        self.assertTrue(
                            all(
                                t['material'] in materials and t['material'] != 'material_0'
                                for t in obj['triangles']
                            )
                        )
                        self.assertNotIn('Kollisions', obj['body'])
            balloon = p.template('3D Entities/PH/PE_Balloon.nmo')
            self.assertFalse(any(o['body'].startswith('PE_UFO') for o in balloon['objects']))
            fan = p.template('3D Entities/PH/P_Modul_18.nmo')
            self.assertEqual([o['body'] for o in fan['objects']], ['P_Modul_18_Rotor'])


class FakeLocalStdout:
    def __init__(self, chunks, block_event=None):
        self._chunks = list(chunks)
        self._block_event = block_event
        self.closed = False

    def read1(self, _size):
        if self._chunks:
            return self._chunks.pop(0)
        if self._block_event is not None:
            self._block_event.wait(timeout=2.0)
        return b''

    def close(self):
        self.closed = True
        if self._block_event is not None:
            self._block_event.set()


class FakeLocalProcess:
    def __init__(self, chunks, block_event=None):
        self.stdin = io.BytesIO()
        self.stdout = FakeLocalStdout(chunks, block_event)
        self.returncode = None

    def poll(self):
        return self.returncode

    def terminate(self):
        self.returncode = 0

    def wait(self, timeout=None):
        self.returncode = 0
        return 0


class LocalPlayPipeTests(unittest.TestCase):
    def test_read_handles_partial_pipe_chunks_eof_and_timeout(self):
        payload = json.dumps({'frame': 0, 'entities': []}).encode()
        half = len(payload) // 2
        play = LocalPlay(Mock())
        play.process = FakeLocalProcess([payload[:half], payload[half:] + b'\n'])
        self.assertEqual(play._read()['frame'], 0)
        with self.assertRaisesRegex(RuntimeError, 'Local engine stopped'):
            play._read()
        play.close()

        release = threading.Event()
        slow_play = LocalPlay(Mock())
        slow_play.process = FakeLocalProcess([], block_event=release)
        try:
            with patch.object(queue.Queue, 'get', side_effect=queue.Empty):
                with self.assertRaisesRegex(RuntimeError, 'timed out'):
                    slow_play._read()
        finally:
            release.set()
            slow_play.close()

    def test_start_continues_warmup_past_intermediate_checkpoint_boundary(self):
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            runtime_dir = root / 'local-play'
            session = Mock()
            session.root = root
            session.current = root / 'draft'
            session.current.mkdir()
            session.game = root / 'game'
            session.game.mkdir()
            session.revision.return_value = 7
            session.native_preview.scene.return_value = ([], [], set(), [])
            session.native_preview.template.return_value = {'objects': [], 'materials': []}

            play = LocalPlay(session)
            play._validate_start = Mock(return_value=([0.0, 5.0, 0.0], 'Wood', 1))
            play._prepare_runtime = Mock(return_value=(runtime_dir, runtime_dir / 'probe.cmo'))
            runtime_dir.mkdir()
            play.minimum_y = -32.0
            play.fall_limit = Mock(return_value=-32.0)
            warmup = math.ceil((6000 + harness.setup_ms(1)) / FRAME_MS) + 2

            steps = []
            ball_entity = {
                'id': 10,
                'name': 'Ball_Wood',
                'visible': True,
                'matrix': [1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 0, 5.0, 0, 1],
            }

            def fake_step(frames, keys=0):
                steps.append(frames)
                if len(steps) == 1:
                    return {
                        'frame': 120,
                        'gameplay': {'deaths': 0, 'checkpoints': 1, 'finished': False},
                        'entities': [ball_entity],
                    }
                return {
                    'frame': warmup,
                    'gameplay': {'deaths': 0, 'checkpoints': 1, 'finished': False},
                    'entities': [ball_entity],
                }

            play._read = Mock(
                return_value={
                    'frame': 0,
                    'gameplay': {'deaths': 0, 'finished': False},
                    'entities': [],
                }
            )
            play._step = fake_step
            play._write_probe_record = Mock()
            with (
                patch(
                    'ballance_editor.local_play.subprocess.Popen', return_value=FakeLocalProcess([])
                ),
                patch('ballance_editor.local_play.project.digest', return_value='deadbeef'),
            ):
                result = play.start(None, [0.0, 5.0, 0.0], 'Wood', sector=1)
            self.assertEqual(steps, [warmup, warmup - 120])
            self.assertEqual(result['status'], 'alive')
            play.close()


if __name__ == '__main__':
    unittest.main()
