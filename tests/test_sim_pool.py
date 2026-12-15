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
    def test_tree_siblings_keep_order_and_release_shared_handles_once(self):
        pool = SimPool(None, 1)
        pool.close = Mock()
        pool.request = Mock(side_effect=[
            dict(node=1, state=snapshot(0)), dict(node=4, state=snapshot(8)), {}, {},
        ])
        pool.exchange = Mock(return_value=dict(ok=True, results=[
            dict(node=2, state=snapshot(5)), dict(node=3, state=snapshot(2)),
        ]))
        parent = PoolSim(pool, snapshot(0))
        children = parent.try_fork_tree(['step 5 1', 'step 2 0', 'step 5 1'])
        pool.exchange.assert_called_once_with(
            'advance_tree', node=1, levels=[['step 5 1', 'step 2 0']],
        )
        self.assertEqual([c.waiting for c in children], [1, 1, 1])
        self.assertEqual([c.receive().frame for c in children], [5, 2, 5])
        self.assertEqual(children[0].step(3).frame, 8)
        self.assertEqual(children[2].state.frame, 5)
        self.assertEqual(parent.state.frame, 0)
        pool.close_many(children)
        parent.close()
        self.assertEqual([c.args[0] for c in pool.request.call_args_list],
                         ['root', 'advance', 'release_batch', 'release'])
        self.assertEqual(pool.request.call_args_list[2].kwargs['nodes'], [4, 3, 2])
        pool.close.assert_called_once()

    def test_only_unknown_tree_operation_falls_back_to_scalar(self):
        pool = SimPool(None, 1)
        pool.close = Mock()
        pool.request = Mock(return_value=dict(node=1, state=snapshot(0)))
        pool.exchange = Mock(side_effect=[
            dict(ok=False, error='command_failed'), dict(ok=False, error='unknown_operation'),
        ])
        parent = PoolSim(pool, snapshot(0))
        commands = ['step 3 0', 'step 5 0']
        with self.assertRaisesRegex(ValueError, 'command_failed'):
            parent.try_fork_tree(commands)
        self.assertIsNone(parent.try_fork_tree(commands))
        self.assertIsNone(parent.try_fork_tree(commands))
        self.assertEqual(pool.exchange.call_count, 2)
        self.assertEqual(pool.branches, 1)
        parent.close()

    def test_tree_rollback_failure_retires_worker(self):
        pool = SimPool(None, 1)
        pool.close = Mock()
        pool.request = Mock(return_value=dict(node=1, state=snapshot(0)))
        pool.exchange = Mock(return_value=dict(ok=False, error='rollback_failed'))
        parent = PoolSim(pool, snapshot(0))
        with self.assertRaisesRegex(ValueError, 'rollback_failed'):
            parent.try_fork_tree(['step 1 0', 'step 2 4'])
        self.assertTrue(pool.broken)
        parent.close()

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
            if op == 'submit_batch':
                return dict(jobs=[dict(job=10 + i, worker=i) for i in range(len(args['items']))])
            if op == 'wait_any':
                return dict(results=[dict(job=args['jobs'][0], ok=False, error='command_failed')])
            if op == 'cancel':
                cancelled.append(args['job'])
                raise OSError('broken pipe')
            return {}

        pool.request = Mock(side_effect=fake_request)
        parent = PoolSim(pool, snapshot(0))
        with self.assertRaisesRegex(ValueError, 'command_failed'):
            parent.probe(5, 0, (1, 2), '0,0;1,0')
        self.assertEqual(cancelled, [11])
        self.assertTrue(pool.broken)
        parent.close()
        pool.close.assert_called_once()

    def test_batch_fork_wait_and_close_preserve_ownership_and_order(self):
        pool = SimPool(None, 16)
        pool.close = Mock()
        calls = []

        def fake_request(op, **args):
            calls.append((op, args))
            if op == 'root':
                return dict(node=1, state=snapshot(0))
            if op == 'submit_batch':
                return dict(
                    jobs=[dict(job=20 + i, worker=i) for i in range(len(args['items']))]
                )
            if op == 'wait_any':
                # Complete out of order (second job first, then first job).
                if 21 in args['jobs']:
                    return dict(
                        results=[dict(job=21, ok=True, node=102, state=snapshot(12))]
                    )
                return dict(
                    results=[dict(job=20, ok=True, node=101, state=snapshot(7))]
                )
            return {}

        pool.request = Mock(side_effect=fake_request)
        parent = PoolSim(pool, snapshot(0))
        children = parent.fork_and_submit_many(['step 7 0', 'step 12 0'])
        self.assertEqual([c.job for c in children], [20, 21])
        first = pool.wait_sims(children)
        self.assertEqual(len(first), 1)
        self.assertIs(first[0][0], children[1])
        self.assertIsNone(first[0][1])
        self.assertEqual(children[1].receive().frame, 12)
        second = pool.wait_sims(children)
        self.assertEqual(len(second), 1)
        self.assertIs(second[0][0], children[0])
        self.assertEqual(children[0].receive().frame, 7)
        pool.close_many(children)
        # Both children's distinct handles were released in one release_batch call.
        release_batches = [args['nodes'] for op, args in calls if op == 'release_batch']
        self.assertEqual(release_batches, [[101, 102]])
        parent.close()
        pool.close.assert_called_once()

    def test_submit_sims_submits_even_when_future_commands_are_queued(self):
        pool = SimPool(None, 4)
        pool.close = Mock()
        submitted = []

        def fake_request(op, **args):
            if op == 'root':
                return dict(node=1, state=snapshot(0))
            if op == 'submit_batch':
                submitted.append(args['items'])
                return dict(jobs=[dict(job=30 + i, worker=i) for i in range(len(args['items']))])
            return {}

        pool.request = Mock(side_effect=fake_request)
        parent = PoolSim(pool, snapshot(0))
        child = parent.fork()
        child.queued.extend(['step 2 0', 'step 3 0'])
        pool.submit_sims([(child, child.queued.popleft())])
        self.assertEqual(child.job, 30)
        self.assertEqual(list(child.queued), ['step 3 0'])
        self.assertEqual(len(submitted), 1)
        self.assertEqual(submitted[0][0]['commands'], ['step 2 0'])
        child.close()
        parent.close()
        pool.close.assert_called_once()

    def test_probe_many_batches_multiple_sims_and_preserves_order(self):
        from ballance.autoplay.pool import _Handle

        pool = SimPool(None, 16)
        pool.close = Mock()
        batches = []
        jobs_meta = {}
        next_job = 100

        def fake_request(op, **args):
            nonlocal next_job
            if op == 'root':
                return dict(node=1, state=snapshot(0))
            if op == 'submit_batch':
                batches.append(args['items'])
                out = []
                for idx, item in enumerate(args['items']):
                    jid = next_job
                    next_job += 1
                    jobs_meta[jid] = item
                    out.append(dict(job=jid, worker=idx % 16))
                return dict(jobs=out)
            if op == 'wait_any':
                # Complete in reversed order across two chunks to test reordering.
                jids = list(reversed(args['jobs']))
                chunk = jids[: max(1, len(jids) // 2)]
                results = []
                for jid in chunk:
                    cmd = jobs_meta[jid]['commands'][0]
                    parts = cmd.split()
                    mask = int(parts[3])
                    node_id = jobs_meta[jid]['node']
                    results.append(dict(
                        job=jid,
                        ok=True,
                        sample=dict(
                            frame=node_id * 100 + mask,
                            deaths=0,
                            checkpoints=0,
                            finished=False,
                            at=[float(mask), 2.0, float(node_id)],
                            speed=0.25,
                            velocity=[0.25, 0.0, 0.0],
                        ),
                    ))
                return dict(results=results)
            return {}

        pool.request = Mock(side_effect=fake_request)
        sim_a = PoolSim(pool, snapshot(0))
        sim_b = PoolSim(pool, snapshot(0), _Handle(2))
        out = pool.probe_many([
            (sim_a, 8, 90, (0, 1, 5), '1,0;2,0'),
            (sim_b, 8, 90, (2, 4), '3,0;4,0'),
            (sim_a, 8, 90, (), '5,0'),
        ])
        # All 5 lookaheads across both sims must go out in ONE submit_batch RPC.
        self.assertEqual(len(batches), 1)
        self.assertEqual(len(batches[0]), 5)
        self.assertEqual([p.keys for p in out[0]], [0, 1, 5])
        self.assertEqual([p.frame for p in out[0]], [100, 101, 105])
        self.assertEqual([p.keys for p in out[1]], [2, 4])
        self.assertEqual([p.frame for p in out[1]], [202, 204])
        self.assertEqual(out[2], [])
        sim_b.close()
        sim_a.close()
        pool.close.assert_called_once()

    def test_probe_many_cancels_remaining_jobs_on_error_and_rejects_foreign_pool(self):
        pool = SimPool(None, 8)
        pool.close = Mock()
        other = SimPool(None, 8)
        other.close = Mock()
        cancelled = []

        def fake_request(op, **args):
            if op == 'root':
                return dict(node=1, state=snapshot(0))
            if op == 'submit_batch':
                return dict(jobs=[dict(job=50 + i, worker=i) for i in range(len(args['items']))])
            if op == 'wait_any':
                return dict(results=[dict(job=50, ok=False, error='boom')])
            if op == 'cancel':
                cancelled.append(args['job'])
                return {}
            return {}

        pool.request = Mock(side_effect=fake_request)
        other.request = Mock(side_effect=fake_request)
        sim_a = PoolSim(pool, snapshot(0))
        sim_other = PoolSim(other, snapshot(0))
        with self.assertRaises(ValueError):
            pool.probe_many([(sim_other, 8, 60, (1,), '1,0')])
        with self.assertRaises(ValueError):
            sim_a.fork_and_submit_many_seqs([[]])
        with self.assertRaises(ValueError):
            pool.probe_many([(sim_a, 8, 60, (0, 1, 2), '1,0')])
        self.assertEqual(sorted(cancelled), [51, 52])
        sim_a.close()
        sim_other.close()
        pool.close.assert_called_once()
        other.close.assert_called_once()

    def test_probe_commands_many_batches_and_preserves_order_and_cancels_on_error(self):
        from ballance.autoplay.pool import _Handle

        # 1) Multi-worker batching, reordering, error cancellation, and validation.
        pool = SimPool(None, 8)
        pool.close = Mock()
        other = SimPool(None, 8)
        other.close = Mock()
        batches = []
        jobs_meta = {}
        cancelled = []
        next_job = 100
        fail_first = False

        def fake_request(op, **args):
            nonlocal next_job
            if op == 'root':
                return dict(node=1, state=snapshot(0))
            if op == 'submit_batch':
                batches.append(args['items'])
                out = []
                for idx, item in enumerate(args['items']):
                    jid = next_job
                    next_job += 1
                    jobs_meta[jid] = item
                    out.append(dict(job=jid, worker=idx % 8))
                return dict(jobs=out)
            if op == 'wait_any':
                if fail_first:
                    return dict(results=[dict(job=args['jobs'][0], ok=False, error='boom')])
                jids = list(reversed(args['jobs']))
                chunk = jids[: max(1, len(jids) // 2)]
                results = []
                for jid in chunk:
                    item = jobs_meta[jid]
                    total = sum(int(cmd.split()[1]) for cmd in item['commands'])
                    st = dict(
                        frame=item['node'] * 100 + total,
                        gameplay=dict(deaths=0, checkpoints=1 if total >= 10 else 0, finished=False),
                        ball=dict(name='Ball_Wood', position=[float(total), 2.0, 0.0],
                                  velocity=[0.5, 0.0, 0.0]),
                    )
                    results.append(dict(job=jid, ok=True, state=st))
                return dict(results=results)
            if op == 'cancel':
                cancelled.append(args['job'])
                return {}
            if op in ('release', 'release_batch'):
                return {}
            raise AssertionError(op)

        pool.request = Mock(side_effect=fake_request)
        other.request = Mock(side_effect=fake_request)
        sim_a = PoolSim(pool, snapshot(0), _Handle(1))
        sim_b = PoolSim(pool, snapshot(0), _Handle(2))
        sim_other = PoolSim(other, snapshot(0), _Handle(1))

        self.assertEqual(pool.probe_commands_many([]), [])
        states = pool.probe_commands_many([
            (sim_a, ['step 4 1', 'step 6 2']),
            (sim_b, ['step 5 0']),
            (sim_a, ['step 3 4']),
        ])
        self.assertEqual(len(batches), 1)
        self.assertEqual(len(batches[0]), 3)
        self.assertTrue(all(item['action'] == 'probe' for item in batches[0]))
        self.assertEqual(batches[0][0]['commands'], ['step 4 1', 'step 6 2'])
        self.assertEqual([st.frame for st in states], [110, 205, 103])
        self.assertEqual([st.checkpoints for st in states], [1, 0, 0])

        with self.assertRaises(ValueError):
            pool.probe_commands_many([(sim_other, ['step 2 1'])])
        with self.assertRaises(ValueError):
            pool.probe_commands_many([(sim_a, [])])

        fail_first = True
        with self.assertRaises(ValueError):
            pool.probe_commands_many([
                (sim_a, ['step 1 0']),
                (sim_b, ['step 2 0']),
                (sim_a, ['step 3 0']),
            ])
        self.assertEqual(len(cancelled), 2)
        sim_a.close()
        sim_b.close()
        sim_other.close()
        pool.close.assert_called_once()
        other.close.assert_called_once()

        # 2) Single-worker synchronous exchange('probe', ...).
        single = SimPool(None, 1)
        single.close = Mock()
        single_calls = []

        def single_req(op, **args):
            single_calls.append((op, args))
            if op == 'probe':
                total = sum(int(cmd.split()[1]) for cmd in args['commands'])
                return dict(state=snapshot(total))
            if op in ('release', 'release_batch'):
                return {}
            raise AssertionError(op)

        single.request = Mock(side_effect=single_req)
        s_sim = PoolSim(single, snapshot(0), _Handle(5))
        single_out = single.probe_commands_many([(s_sim, ['step 2 1', 'step 3 2'])])
        self.assertEqual([st.frame for st in single_out], [5])
        self.assertEqual(single_calls[0][0], 'probe')
        self.assertEqual(single_calls[0][1], dict(node=5, commands=['step 2 1', 'step 3 2']))
        s_sim.close()
        single.close.assert_called_once()

    def test_run_many_advances_in_one_job_and_rebase_ignores_root_limit(self):
        from ballance.autoplay.pool import _Handle

        pool = SimPool(None, 4)
        pool.close = Mock()
        submitted = []
        released = []

        def fake_request(op, **args):
            if op == 'submit':
                submitted.append(args)
                return dict(job=77)
            if op == 'wait':
                assert args['job'] == 77
                return dict(node=9, state=snapshot(8))
            if op == 'release':
                released.append(args['node'])
                return {}
            if op == 'release_batch':
                released.extend(args['nodes'])
                return {}
            raise AssertionError(op)

        pool.request = Mock(side_effect=fake_request)
        sim = PoolSim(pool, snapshot(0), _Handle(1))
        self.assertEqual(sim.run_many([]).frame, 0)
        self.assertEqual(submitted, [])

        st = sim.run_many(['step 4 1', 'step 4 2'])
        self.assertEqual(st.frame, 8)
        self.assertEqual(sim.handle.node, 9)
        self.assertEqual(released, [1])
        self.assertEqual(
            submitted,
            [dict(action='advance', node=1, commands=['step 4 1', 'step 4 2'])],
        )

        # rebase ignores non-fatal root_limit and raises on real errors.
        pool.exchange = Mock(return_value=dict(ok=False, error='root_limit'))
        sim.rebase()
        self.assertEqual(sim.handle.node, 9)
        self.assertFalse(pool.broken)

        pool.exchange = Mock(return_value=dict(ok=False, error='boom'))
        with self.assertRaises(ValueError):
            sim.rebase()

        sim.close()
        pool.close.assert_called_once()

    def test_submit_sims_defers_duplicate_sim_entries_after_batch(self):
        pool = SimPool(None, 4)
        pool.close = Mock()
        submitted = []

        def fake_request(op, **args):
            if op == 'root':
                return dict(node=1, state=snapshot(0))
            if op == 'submit_batch':
                submitted.append(args['items'])
                return dict(jobs=[dict(job=30 + i, worker=i) for i in range(len(args['items']))])
            return {}

        pool.request = Mock(side_effect=fake_request)
        parent = PoolSim(pool, snapshot(0))
        child = parent.fork()
        pool.submit_sims([(child, 'step 2 0'), (child, 'step 3 0')])
        self.assertEqual(child.job, 30)
        self.assertEqual(list(child.queued), ['step 3 0'])
        self.assertEqual(len(submitted), 1)
        self.assertEqual(submitted[0], [dict(action='advance', node=1, commands=['step 2 0'])])
        child.close()
        parent.close()
        pool.close.assert_called_once()

    def test_run_many_preserves_unconsumed_send_replies(self):
        from ballance.autoplay.pool import _Handle

        pool = SimPool(None, 4)
        pool.close = Mock()
        next_job = 50
        submitted = []

        def fake_request(op, **args):
            nonlocal next_job
            if op == 'submit':
                submitted.append(args)
                next_job += 1
                return dict(job=next_job)
            if op == 'wait':
                if args['job'] == 51:
                    return dict(node=2, state=snapshot(1))
                if args['job'] == 52:
                    return dict(node=3, state=snapshot(5))
                if args['job'] == 53:
                    return dict(node=4, state=snapshot(7))
            if op == 'release':
                return {}
            raise AssertionError((op, args))

        pool.request = Mock(side_effect=fake_request)
        sim = PoolSim(pool, snapshot(0), _Handle(1))
        sim.send('step 1 0')
        st = sim.run_many(['step 4 1'])
        self.assertEqual(st.frame, 5)
        self.assertEqual(sim.handle.node, 3)
        self.assertEqual(submitted[1]['commands'], ['step 4 1'])
        st2 = sim.run_many(['step 1 0', 'step 1 0'])
        self.assertEqual(st2.frame, 7)
        self.assertEqual(sim.handle.node, 4)
        self.assertEqual(sim.receive().frame, 1)
        sim.close()
        pool.close.assert_called_once()

    def test_wait_sims_batches_zero_ref_releases_and_flushes_on_close_or_rebase(self):
        from ballance.autoplay.pool import _Handle

        pool = SimPool(None, 4)
        pool.close = Mock()
        calls = []

        def fake_request(op, **args):
            calls.append((op, args))
            if op == 'submit_batch':
                return dict(jobs=[dict(job=50 + i, worker=i) for i in range(len(args['items']))])
            if op == 'wait_any':
                return dict(
                    results=[dict(job=args['jobs'][0], ok=True, node=201, state=snapshot(10))]
                )
            if op in ('release', 'release_batch'):
                return {}
            raise AssertionError((op, args))

        pool.request = Mock(side_effect=fake_request)
        sim = PoolSim(pool, snapshot(0), _Handle(100))
        # fork() reuses cached immutable State without reparsing snapshot.
        child = sim.fork()
        self.assertIs(child.state, sim.state)
        child.close()
        # Submit on sim (whose handle 100 now has references=1) so wait_sims queues node 100.
        pool.submit_sims([(sim, 'step 10 0')])
        done = pool.wait_sims([sim])
        self.assertEqual(len(done), 1)
        # Deferred release is buffered rather than firing a 1-node RPC mid-loop.
        self.assertEqual([op for op, _ in calls if op in ('release', 'release_batch')], [])
        # Closing sim flushes buffered node 100 together with current handle 201 in one batch.
        sim.close()
        release_batches = [args['nodes'] for op, args in calls if op == 'release_batch']
        self.assertEqual(release_batches, [[100, 201]])
        pool.close.assert_called_once()

    def test_bodies_false_falls_back_cleanly_on_older_pool_cli(self):
        pool = SimPool(None, 4)
        pool.close = Mock()
        seen_items = []

        def fake_exchange(op, **args):
            if op == 'root':
                return dict(ok=True, node=1, state=snapshot(0))
            if op == 'submit_batch':
                items = args['items']
                seen_items.append(items)
                if any('bodies' in it for it in items):
                    return dict(ok=False, error='invalid_request')
                return dict(ok=True, jobs=[dict(job=10 + i, worker=0) for i in range(len(items))])
            if op == 'wait_any':
                return dict(
                    ok=True,
                    results=[dict(job=j, ok=True, state=snapshot(j)) for j in args['jobs']],
                )
            return dict(ok=True)

        pool.exchange = Mock(side_effect=fake_exchange)
        parent = PoolSim(pool, snapshot(0))
        states = pool.probe_commands_many([(parent, ['step 2 0'])], bodies=False)
        self.assertEqual([s.frame for s in states], [10])
        self.assertFalse(pool._supports_bodies_flag)
        # First call tried bodies=False, second retried without bodies; subsequent calls omit it.
        self.assertEqual(seen_items[0][0].get('bodies'), False)
        self.assertNotIn('bodies', seen_items[1][0])
        states2 = pool.probe_commands_many([(parent, ['step 3 0'])], bodies=False)
        self.assertEqual([s.frame for s in states2], [10])
        self.assertEqual(len(seen_items), 3)
        self.assertNotIn('bodies', seen_items[2][0])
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
