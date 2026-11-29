"""Ownership and FIFO semantics of the native solver adapter."""

from contextlib import ExitStack, closing
import os
from pathlib import Path
import sys
import unittest
from tempfile import TemporaryDirectory
from unittest.mock import Mock

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from ballance.autoplay.pool import PoolSim, SimPool
from ballance.autoplay.sim import Sim
from ballance.core.nmo import Nmo


def snapshot(frame):
    return dict(frame=frame, gameplay=dict(deaths=0, checkpoints=0, finished=False))


class SimPoolTests(unittest.TestCase):
    def test_forks_share_source_and_pipeline_replies_in_order(self):
        pool = SimPool(None, 4)
        pool.close = Mock()
        pool.request = Mock(
            side_effect=[
                dict(node=1, state=snapshot(0)),
                dict(job=11),
                dict(node=2, state=snapshot(2)),
                dict(job=12),
                dict(node=3, state=snapshot(5)),
                {},
                {},
                {},
            ]
        )
        parent = PoolSim(pool, snapshot(0))
        child = parent.fork()
        child.send('step 2 1')
        child.send('step 3 0')
        self.assertEqual(child.waiting, 2)
        self.assertEqual(child.receive().frame, 2)
        self.assertEqual(parent.state.frame, 0)
        self.assertEqual(child.receive().frame, 5)
        parent.close()
        child.close()
        child.close()
        self.assertEqual(
            [c.kwargs['node'] for c in pool.request.call_args_list if c.args[0] == 'release'],
            [2, 1, 3],
        )
        pool.close.assert_called_once()

    def test_closing_a_pending_branch_cancels_job_and_preserves_sibling(self):
        pool = SimPool(None, 4)
        pool.close = Mock()
        pool.request = Mock(side_effect=[dict(node=1, state=snapshot(0)), dict(job=9), {}, {}])
        parent = PoolSim(pool, snapshot(0))
        child = parent.fork()
        child.send('step 5 1')
        child.close()
        pool.request.assert_called_with('cancel', job=9)
        pool.close.assert_not_called()
        parent.close()
        pool.request.assert_called_with('release', node=1)
        pool.close.assert_called_once()

    def test_pipelined_sends_do_not_block_concurrent_branches(self):
        pool = SimPool(None, 4)
        pool.close = Mock()
        calls = []

        def fake_request(op, **args):
            calls.append((op, args))
            if op == 'root':
                return dict(node=1, state=snapshot(0))
            if op == 'submit':
                return dict(job=len(calls))
            if op == 'wait':
                return dict(node=100 + args['job'], state=snapshot(args['job']))
            return {}

        pool.request = Mock(side_effect=fake_request)
        parent = PoolSim(pool, snapshot(0))
        a = parent.fork()
        b = parent.fork()
        a.send('step 1 0')
        a.send('step 2 0')
        b.send('step 3 0')
        b.send('step 4 0')
        # Neither branch waited during send(); each has one job in flight and one queued.
        self.assertEqual([op for op, _ in calls], ['root', 'submit', 'submit'])
        self.assertEqual(a.waiting, 2)
        self.assertEqual(b.waiting, 2)
        self.assertEqual(a.receive().frame, 2)
        self.assertEqual(b.receive().frame, 3)
        self.assertEqual(a.receive().frame, 5)
        self.assertEqual(b.receive().frame, 7)
        a.close()
        b.close()
        parent.close()
        pool.close.assert_called_once()

    def test_broken_pool_cleanup_releases_handles_kills_process_and_preserves_error(self):
        class FakeProcess:
            def __init__(self):
                self.stdin = Mock()
                self.stdout = Mock()
                self.stdout.readline.return_value = ''
                self.killed = False
                self.exited = False
                self.waited = False

            def poll(self):
                return None if not self.killed else -9

            def kill(self):
                self.killed = True

            def wait(self):
                self.waited = True
                return -9 if self.killed else 0

            def __exit__(self, *args):
                self.exited = True

        proc = FakeProcess()
        pool = SimPool(proc, 4)
        parent = PoolSim(pool, snapshot(0))
        # Seed root without hitting FakeProcess, then let a probe fail on EOF.
        parent._accept(dict(node=1, state=snapshot(0)))
        sibling = parent.fork()
        sibling.job = 77
        with self.assertRaises(ValueError):
            sibling.receive()
        self.assertTrue(pool.broken)
        # Closing both branches must not mask/cascade errors and must kill + reap the process.
        sibling.close()
        self.assertEqual(pool.branches, 1)
        self.assertFalse(proc.exited)
        parent.close()
        self.assertEqual(pool.branches, 0)
        self.assertTrue(proc.killed)
        self.assertTrue(proc.waited)
        self.assertTrue(proc.exited)

    def test_pool_connection_close_checks_exit_status_and_kills_on_error(self):
        from ballance.autoplay.pool import PoolConnection

        class StatusProcess:
            def __init__(self, reply_line, status):
                self.stdin = Mock()
                self.stdout = Mock()
                self.stdout.readline.return_value = reply_line
                self.stdout.read.return_value = ''
                self.status = status
                self.killed = False
                self.exited = False

            def poll(self):
                return None if (self.status is None and not self.killed) else (self.status or -9)

            def kill(self):
                self.killed = True

            def wait(self):
                return self.status if self.status is not None else -9

            def __exit__(self, *args):
                self.exited = True

        bad_exit = StatusProcess('{"id":1,"ok":true}\n', 5)
        with self.assertRaisesRegex(RuntimeError, 'status 5'):
            PoolConnection(bad_exit).close()
        self.assertTrue(bad_exit.exited)

        wedged = StatusProcess('{"id":1,"ok":false,"error":"close_failed"}\n', None)
        with self.assertRaisesRegex(ValueError, 'close_failed'):
            PoolConnection(wedged).close()
        self.assertTrue(wedged.killed)
        self.assertTrue(wedged.exited)

    def test_probe_cancels_remaining_jobs_without_masking_error(self):
        pool = SimPool(None, 4)
        pool.close = Mock()
        cancelled = []

        def fake_request(op, **args):
            if op == 'root':
                return dict(node=1, state=snapshot(0))
            if op == 'submit':
                return dict(job=10 + (0 if ' 1 ' in args['commands'][0] else 1))
            if op == 'wait':
                raise ValueError('worker_retired')
            if op == 'cancel':
                cancelled.append(args['job'])
                raise OSError('broken pipe')
            return {}

        pool.request = Mock(side_effect=fake_request)
        parent = PoolSim(pool, snapshot(0))
        with self.assertRaisesRegex(ValueError, 'worker_retired'):
            parent.probe(5, 0, (1, 2), '0,0;1,0')
        self.assertEqual(len(cancelled), 1)
        self.assertTrue(pool.broken)
        parent.close()
        pool.close.assert_called_once()


@unittest.skipUnless(
    os.environ.get('NMO_TEST_PHYSICS') == '1'
    and all(os.environ.get(key) for key in ('BALLANCE', 'NMO_TEST_CLI')),
    'requires a checkpoint-enabled CLI and the game assets',
)
class NativeSimPoolTests(unittest.TestCase):
    def test_probe_and_parent_continuation_match_fork(self):
        game = Path(os.environ['BALLANCE'])
        nmo = Nmo(os.environ['NMO_TEST_CLI'])
        configs = ([('fork', 1)] if os.name == 'posix' else []) + [
            ('pool', 1),
            ('pool', 4),
            ('pool', 8),
        ]
        with TemporaryDirectory() as folder, ExitStack() as stack:
            worlds = []
            for backend, workers in configs:
                world = Sim.start(
                    nmo,
                    game,
                    1,
                    Path(folder) / f'{backend}{workers}',
                    backend=backend,
                    workers=workers,
                )
                worlds.append(stack.enter_context(closing(world)))
            road = '45.5,-150.5;42.5,-148.5;31.5,-148.5'
            for hold, after, keys in [(1, 0, (0, 1, 15)), (7, 23, (4, 4, 8))]:
                replies = [world.probe(hold, after, keys, road) for world in worlds]
                self.assertTrue(all(reply == replies[0] for reply in replies))
            copies = [stack.enter_context(closing(world.fork())) for world in worlds]
            for world in copies:
                world.send(f'steer 90 0 {road}')
                world.send('step 2 0')
            for _ in range(2):
                states = [world.receive() for world in copies]
                self.assertTrue(all(state == states[0] for state in states))
            parents = [world.step(1) for world in worlds]
            self.assertTrue(all(state == parents[0] for state in parents))
            for world in worlds:
                world.close()
            resumed = [world.step(3, 2) for world in copies]
            self.assertTrue(all(state == resumed[0] for state in resumed))
