"""Coverage of the frame oracle and the archived search tree without retail assets."""

import csv
import io
import json
import os
import subprocess
import sys
import unittest
from contextlib import nullcontext, redirect_stderr, redirect_stdout
from pathlib import Path
from tempfile import TemporaryDirectory
from types import SimpleNamespace
from unittest.mock import MagicMock, patch
from zipfile import ZipFile

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from ballance.verify.checkpoint import (
    BODY,
    FIXTURES,
    check_artifact,
    check_node_probes,
    compare,
    compare_snapshots,
    observation_digest,
    read_frames,
    record_node_inputs,
    replay_nodes,
)
from ballance.verify.checkpoint_benchmark import restore_orders, windows_peak_working_set
from ballance.autoplay.sim import Sim

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'scripts'))
import ballance_benchmark_nodes as benchmark_nodes
import ballance_benchmark_pool as benchmark_pool


class CheckpointBaselineTests(unittest.TestCase):
    def test_inventory_measures_each_edge_before_its_first_capture(self):
        rows = []
        states = []
        for frame in range(3):
            state = dict(
                frame=frame, keys=0, ivp=[], gameplay=dict(deaths=0, checkpoints=0, finished=False)
            )
            states.append(state)
            rows.append(
                dict(
                    serial=str(frame),
                    parent='0' if frame else '',
                    commands=json.dumps([f'step {frame} 0']),
                    frame=frame,
                    bodies=0,
                    state_sha256=observation_digest(state),
                )
            )
        published = set()
        switched = []

        def request(op, node=None, commands=None, observe=True, **kwargs):
            if op == 'setup' or op == 'release':
                return {}
            if op == 'restore':
                if not observe:
                    switched.append(node)
                return dict(state=states[node], restore_ns=10)
            if op == 'probe':
                if commands == ['step 1 1']:
                    return dict(state=dict(frame=node + 1), rollback_ns=20)
                child = int(commands[0].split()[1])
                self.assertNotIn(child, published)
                return dict(state=states[child], rollback_ns=30)
            child = 0 if op == 'root' else int(commands[0].split()[1])
            published.add(child)
            return dict(
                state=states[child],
                node=child,
                bytes=1,
                capture_ns=1,
                workspace=1,
                geometry_bytes=0,
                wave_bytes=0,
            )

        with (
            patch.object(benchmark_pool, 'sector_worker') as context,
            patch.object(benchmark_pool, 'first_root_rollback', return_value=71) as cold_root,
        ):
            context.return_value.__enter__.return_value = MagicMock(request=request, peak_rss=1)
            result = benchmark_pool.inventory(None, None, None, 1, 1, rows, 3)
        cold_root.assert_called_once_with(None, None, None, 1, 1, states[0])
        self.assertEqual(result['root']['unsaved_restore_ns'], 71)
        self.assertEqual([n['edge_rollback_ns'] for n in result['children']], [30, 30])
        self.assertEqual(switched[0], 0)
        self.assertEqual(len(switched), 7)
        self.assertTrue(all(a != b for a, b in zip(switched, switched[1:])))

    def test_first_root_probe_uses_a_fresh_worker_and_an_unrestored_reference(self):
        root = {'frame': 31, 'keys': 0, 'ball': {'id': 3}}
        next_frame = {'frame': 32, 'keys': 1, 'ball': {'id': 3}}
        worker_replies = [
            {}, dict(state=root, node=8), dict(state=next_frame, rollback_ns=201234),
            dict(state=root), dict(state=next_frame, node=9),
        ]
        for changed_reply in (None, 2, 3, 4):
            with self.subTest(changed_reply=changed_reply):
                reference = MagicMock()
                reference.request.side_effect = [dict(state=root), dict(state=next_frame)]
                cold = MagicMock()
                replies = [reply.copy() for reply in worker_replies]
                if changed_reply is not None:
                    replies[changed_reply]['state'] = {**replies[changed_reply]['state'], 'keys': 7}
                cold.request.side_effect = replies
                with patch.object(
                    benchmark_pool, 'sector_worker',
                    side_effect=[nullcontext(reference), nullcontext(cold)],
                ) as start:
                    if changed_reply is None:
                        ns = benchmark_pool.first_root_rollback(None, None, Path('.'), 6, 2, root)
                        self.assertEqual(ns, 201234)
                    else:
                        with self.assertRaisesRegex(ValueError, 'rollback or continuation'):
                            benchmark_pool.first_root_rollback(None, None, Path('.'), 6, 2, root)
                reference_start, cold_start = start.call_args_list
                self.assertNotEqual(reference_start.args[2], cold_start.args[2])
                self.assertEqual(
                    [c.args[0] for c in reference.request.call_args_list], ['setup', 'setup']
                )
                self.assertEqual(
                    [c.args[0] for c in cold.request.call_args_list],
                    ['setup', 'root', 'probe', 'restore', 'advance'],
                )

    def test_both_benchmarks_gate_roots_separately_from_children(self):
        phases = {'engine_commit': 100000, 'physics_restore': 100001}
        child = dict(
            parent='0', bytes=10, engine=2, physics=2, host=2, handle=2, waves=0, geometry=2,
            capture_ns=100, restore_ns=[1000], original_step_roundtrip_ns=100,
            resumed_step_roundtrip_ns=100, unsaved_restore_phases_ns={'engine_commit': 200000},
            unsaved_ns=200000, edge_rollback_ns=200000, roundtrip_ns=100,
        )
        root = dict(parent='', unsaved_restore_phases_ns=phases)
        groups = {(1, 1): []}, {'1': {'roots': 1, 'children': 1}}
        with TemporaryDirectory() as directory:
            output = Path(directory) / 'report.json'
            for driver, entry, sector, extra in [
                (benchmark_nodes, 'measure', {'nodes': [root, child]}, []),
                (benchmark_pool, 'inventory',
                 {'root': {'unsaved_restore_ns': sum(phases.values())}, 'children': [child]},
                 ['--suite', 'inventory']),
            ]:
                with (
                    self.subTest(entry=entry),
                    patch.object(driver, 'read_node_inventory', return_value=groups),
                    patch.object(driver, entry, return_value={'level': 1, 'sector': 1, **sector}),
                    patch.object(sys, 'argv', [
                        entry, '--game', directory, '--nmo', sys.executable, '--output',
                        str(output), '--require-budget', *extra,
                    ]),
                    redirect_stdout(io.StringIO()), redirect_stderr(io.StringIO()),
                ):
                    with self.assertRaises(SystemExit) as stopped:
                        driver.main()
                    self.assertEqual(stopped.exception.code, 1)
                    report = json.loads(output.read_text())
                    stats = report['summary']['root_unsaved_restore_ns']
                    self.assertEqual(stats['over'], 1)
                    self.assertEqual(stats['count'], 1)
                    self.assertEqual(stats['max'], 200001)
                    if driver is benchmark_nodes:
                        with patch.object(sys, 'argv', [*sys.argv, '--root-limit-us', '500']):
                            driver.main()
                        relaxed = json.loads(output.read_text())['summary']
                        self.assertEqual(relaxed['root_unsaved_restore_ns']['limit_ns'], 500000)
                        self.assertEqual(relaxed['root_unsaved_restore_ns']['over'], 0)
                        self.assertEqual(relaxed['root_unsaved_restore_ns']['over_200us'], 1)
                        self.assertEqual(
                            relaxed['unsaved_restore_ns'], report['summary']['unsaved_restore_ns']
                        )
                    key = 'unsaved_restore_ns' if driver is benchmark_nodes else 'unsaved_ns'
                    self.assertEqual(report['summary'][key]['count'], 1)
                    self.assertEqual(report['summary'][key]['over'], 0)

    def test_single_stream_root_limit_preserves_child_limits(self):
        root = {'parent': '', 'unsaved_restore_phases_ns': {'engine_commit': 500000}}
        child = dict.fromkeys((
            'engine', 'physics', 'host', 'handle', 'waves', 'geometry', 'capture_ns',
            'original_step_roundtrip_ns', 'resumed_step_roundtrip_ns',
        ), 0)
        child.update(parent='0', bytes=200001, restore_ns=[200001],
                     unsaved_restore_phases_ns={'engine_commit': 200001})
        summary = benchmark_nodes.summarize([root, child], root_limit_ns=500000)
        self.assertEqual(summary['root_unsaved_restore_ns']['over'], 0)
        self.assertEqual(summary['root_unsaved_restore_ns']['over_200us'], 1)
        for metric in ('bytes', 'restore_ns', 'unsaved_restore_ns'):
            self.assertEqual(summary[metric]['over'], 1)
        root['unsaved_restore_phases_ns']['engine_commit'] += 1
        summary = benchmark_nodes.summarize([root, child], root_limit_ns=500000)
        self.assertEqual(summary['root_unsaved_restore_ns']['over'], 1)

    def test_restore_orders_cover_all_children_without_self_transitions(self):
        previous = 0
        for order in restore_orders([1, 2, 3], 30, 1, 1):
            self.assertNotEqual(order[0], previous)
            self.assertEqual(sorted(order), [1, 2, 3])
            previous = order[-1]

    @unittest.skipUnless(sys.platform == 'win32', 'native Windows memory counter')
    def test_windows_peak_working_set(self):
        self.assertGreater(windows_peak_working_set(os.getpid()), 0)

    def test_close_detects_failure_after_last_successful_reply(self):
        payload = json.dumps(dict(frame=1, gameplay=dict(deaths=0, checkpoints=0, finished=False)))
        program = f'import sys; print({payload!r}, flush=True); sys.stdin.read(); sys.exit(7)'
        with subprocess.Popen(
            [sys.executable, '-c', program],
            stdin=subprocess.PIPE,
            stdout=subprocess.PIPE,
            text=True,
        ) as process:
            sim = Sim(process.stdin, process.stdout, Path('.'), process)
            with self.assertRaisesRegex(RuntimeError, 'status 7'):
                sim.close()

    def test_node_replay_checks_visited_counts_against_manifest(self):
        with (
            TemporaryDirectory() as tmp,
            patch.object(Sim, 'start'),
            patch('ballance.verify.checkpoint.check_forks') as visit,
        ):
            folder = Path(tmp)
            visit.side_effect = lambda sim, edges, root: sum(map(len, edges.values()))
            self.assertEqual(
                replay_nodes(None, folder, folder, 'fork'),
                {'mode': 'fork', 'roots': 9, 'children': 549},
            )
            visit.side_effect = lambda sim, edges, root: 1
            with self.assertRaisesRegex(ValueError, 'expected 549 children, got 0'):
                replay_nodes(None, folder, folder, 'fork')

    def test_probe_batch_requires_one_reply_per_candidate(self):
        root = {'frame': 17, 'gameplay': {'deaths': 0, 'checkpoints': 0, 'finished': False}}
        reply = {
            'probe': 0,
            'frame': 22,
            'deaths': 0,
            'checkpoints': 0,
            'finished': False,
            'at': [1, 2, 3],
            'speed': 0.5,
        }
        for replies, error in [
            ([reply], 'missing'),
            ([reply, reply], 'repeated'),
            ([dict(reply, probe=-1)], 'invalid'),
        ]:
            with self.subTest(error=error):
                stream = io.StringIO('\n'.join(map(json.dumps, [root, *replies, root])))
                sim = Sim(io.StringIO(), stream, Path('.'))
                with self.assertRaisesRegex(RuntimeError, error):
                    sim.probe(5, 0, (4, 9), '1,2')

    def test_recorded_node_inputs_follow_actual_frame_counts_and_steering(self):
        with TemporaryDirectory() as tmp, patch.object(Sim, 'start') as start:
            folder = Path(tmp)
            (folder / 'steer.csv').write_text('frame,up,down,left,right\n3,1,0,1,0\n4,0,0,0,1\n')
            sim = start.return_value
            sim.state.frame = 1
            sim.run.side_effect = [SimpleNamespace(frame=f) for f in (3, 5, 6)]
            end = dict(
                frame=6, keys=0, ivp=[], gameplay=dict(deaths=0, checkpoints=0, finished=False)
            )
            sim.receive_snapshot.return_value = end
            tape, digest = record_node_inputs(
                None, folder, folder, 1, 1, ['step 10 2', 'steer 10 0 3,4', 'step 1 0'], True
            )
            self.assertEqual(tape, bytes((0, 2, 2, 5, 8, 0)))
            self.assertEqual(digest, observation_digest(end))

    def test_short_tape_and_reference_cover_every_frame(self):
        manifest = json.loads((FIXTURES / 'manifest.json').read_text())
        check_artifact(FIXTURES / 'short.zip', manifest['sha256']['short.zip'])
        with ZipFile(FIXTURES / 'short.zip') as z:
            tape = z.read('level-1/input-keys.bin')
            with z.open('level-1/A/frames.bin') as source:
                frames = [h[:2] for h, _ in read_frames(source)]
        self.assertEqual(len(tape), 501)
        self.assertEqual(frames, list(enumerate(bytes([0]) + tape)))

    def test_object_order_and_signed_zero(self):
        rows = [[entity, 1, 0, 0, *([0.0] * 13)] for entity in [2, 1]]
        expected = {row[0]: BODY.pack(*row) for row in reversed(rows)}
        header = (4, 0, 0, 0, 0, 0, 2)
        doc = {
            'frame': 4,
            'keys': 0,
            'ivp': rows,
            'gameplay': {'deaths': 0, 'checkpoints': 0, 'finished': False},
        }
        compare(doc, header, expected)
        rows[0][11] = -0.0
        with self.assertRaisesRegex(ValueError, 'frame 4, entity 2, vx'):
            compare(doc, header, expected)
        rows.pop()
        with self.assertRaisesRegex(ValueError, r'missing=\[1\]'):
            compare(doc, header, expected)

    def test_each_search_edge_continues_an_earlier_node_in_its_sector(self):
        path = FIXTURES / 'nodes.csv'
        manifest = json.loads((FIXTURES / 'manifest.json').read_text())
        check_artifact(path, manifest['sha256'][path.name])
        frames = {}
        roots = []
        with path.open(encoding='utf-8', newline='') as source:
            for row in csv.DictReader(source):
                level, sector, serial, frame = (
                    int(row[k]) for k in ('level', 'sector', 'serial', 'frame')
                )
                key = (level, sector, serial)
                self.assertNotIn(key, frames)
                if row['parent']:
                    parent = frames[level, sector, int(row['parent'])]
                    self.assertLessEqual(parent, frame)
                    self.assertTrue(json.loads(row['commands']))
                else:
                    self.assertEqual(serial, 0)
                    roots.append(key)
                frames[key] = frame
        self.assertEqual(len(roots), 9)
        self.assertEqual(len(frames) - len(roots), 549)

    def test_ivp_bits_match_float_digest_and_pinpoint_nan_and_skip_keys(self):
        import struct

        vals = [1.25, -2.5, 3.75, 0.0, 0.0, 0.0, 1.0, -0.0, 0.5, -0.25, 0.125, -0.5, 2.0]
        bits = [struct.unpack('<Q', struct.pack('<d', v))[0] for v in vals]
        base_float = {
            'frame': 12,
            'keys': 1,
            'ivp': [[42, 1, 0, 0, *vals]],
            'gameplay': {'deaths': 0, 'checkpoints': 0, 'finished': False},
        }
        base_bits = {
            'frame': 12,
            'keys': 1,
            'ivp_bits': [[42, 1, 0, 0, *bits]],
            'gameplay': {'deaths': 0, 'checkpoints': 0, 'finished': False},
        }
        self.assertEqual(observation_digest(base_float), observation_digest(base_bits))
        header = (12, 1, 0, 0, 0, 0, 1)
        expected = {42: BODY.pack(42, 1, 0, 0, *vals)}
        # Perturbed frame with unchanged physics skips keys only when skip_keys=True.
        perturbed = {**base_bits, 'keys': 9}
        with self.assertRaisesRegex(ValueError, 'frame 12, keys: expected 1, got 9'):
            compare(perturbed, header, expected)
        compare(perturbed, header, expected, skip_keys=True)
        # Non-finite IEEE-754 bit patterns (qNaN) are pinpointed by entity + field.
        nan_bits = list(bits)
        nan_bits[2] = 0x7FF8000000000000  # pz = qNaN
        corrupt = {**base_bits, 'ivp_bits': [[42, 1, 0, 0, *nan_bits]]}
        with self.assertRaisesRegex(
            ValueError, 'frame 12, entity 42, pz: expected 0x400e000000000000, got 0x7ff8000000000000'
        ):
            compare_snapshots(corrupt, base_bits)

    def test_compare_snapshots_pinpoints_dual_live_diagnostics_and_node_fallback(self):
        diag = {
            'engine_time_bits': 0x4030000000000000,
            'ivp_has_env': True,
            'ivp_time_bits': 0x3F91111111111111,
            'ivp_next_psi_time_bits': 0x3FA1111111111111,
            'ivp_movement_check_countdown': 12,
            'camera_matrix_bits': [0x3F800000] * 16,
            'engine_random_state': 12345,
            'next_engine_id': 900,
            'live_objects': 120,
            'pending_messages': 1,
            'pending_message_hash': 0xCAFEBABE,
            'received_messages': 0,
            'received_message_hash': 0x1,
            'delayed_links': 2,
            'delayed_link_hash': 0x2,
            'waits': 3,
            'wait_hash': 0x3,
            'active_scripts': 4,
            'active_behaviors': 9,
            'joint_count': 2,
            'ivp_joint_count': 2,
            'liquid_count': 1,
        }
        base = {
            'frame': 20,
            'keys': 0,
            'ivp_bits': [[7, 1, 0, 0, *([0] * 13)]],
            'diag': diag,
            'gameplay': {'deaths': 0, 'checkpoints': 0, 'finished': False},
        }
        compare_snapshots(base, base)
        for field, bad_value, pattern in [
            ('ivp_time_bits', 0x3F91111111111112, r'diag\.ivp_time_bits: expected 0x3f91111111111111'),
            ('engine_random_state', 99999, r'diag\.engine_random_state: expected 12345, got 99999'),
            ('pending_message_hash', 0xDEAD, r'diag\.pending_message_hash: expected 0x00000000cafebabe'),
            ('joint_count', 1, r'diag\.joint_count: expected 2, got 1'),
            ('camera_matrix_bits', [0x3F800000] * 12 + [0x40000000] + [0x3F800000] * 3,
             r'diag\.camera_matrix_bits\[12\]: expected 0x3f800000, got 0x40000000'),
        ]:
            mutated = {**base, 'diag': {**diag, field: bad_value}}
            with self.assertRaisesRegex(ValueError, pattern):
                compare_snapshots(mutated, base)

        # Node digest mismatch falls back to compare_snapshots() and names entity + field.
        ref_snap = {
            'frame': 20,
            'keys': 0,
            'ivp': [[7, 1, 0, 0, *([0.0] * 13)]],
            'gameplay': {'deaths': 0, 'checkpoints': 0, 'finished': False},
        }
        bad_sim_snap = {
            'frame': 20,
            'keys': 0,
            'probe_backend': 'checkpoint',
            'ivp_bits': [[7, 1, 0, 0, 0x3FF0000000000000, *([0] * 12)]],
            'gameplay': {'deaths': 0, 'checkpoints': 0, 'finished': False},
        }
        node = {
            'level': '1',
            'sector': '1',
            'serial': '5',
            'parent': '0',
            'frame': '20',
            'bodies': '1',
            'commands': '[]',
            'state_sha256': observation_digest(ref_snap),
        }
        sim = MagicMock()
        sim.receive_snapshot.return_value = bad_sim_snap
        reference = MagicMock()
        reference.receive_snapshot.return_value = ref_snap
        with self.assertRaisesRegex(ValueError, r'checkpoint: Level 1, sector 1, node 5: frame 20, entity 7, px'):
            check_node_probes(sim, reference, {}, node, '')
