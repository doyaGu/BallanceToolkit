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


@unittest.skipUnless(
    os.name == 'posix'
    and os.environ.get('NMO_TEST_PHYSICS') == '1'
    and all(os.environ.get(key) for key in ('BALLANCE', 'NMO_TEST_CLI')),
    'requires a checkpoint-enabled CLI, fork and the game assets',
)
class NativeSimPoolTests(unittest.TestCase):
    def test_probe_and_parent_continuation_match_fork(self):
        game = Path(os.environ['BALLANCE'])
        nmo = Nmo(os.environ['NMO_TEST_CLI'])
        with TemporaryDirectory() as folder, ExitStack() as stack:
            worlds = []
            for backend, workers in [('fork', 1), ('pool', 1), ('pool', 4), ('pool', 8)]:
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
