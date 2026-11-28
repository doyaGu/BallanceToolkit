"""Verification of the real seeker's pool adapter and its order evidence."""

import sys
import unittest
from copy import deepcopy
from pathlib import Path
from unittest.mock import Mock

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from ballance.verify.pool_search import PoolWorld, SearchPool, compare_searches, completion_reversal


class SearchPoolTests(unittest.TestCase):
    def test_order_witness_requires_disjoint_waves(self):
        with self.assertRaisesRegex(ValueError, 'no change'):
            completion_reversal([[1, 2], [3]], [[2, 1], [3]])
        with self.assertRaisesRegex(ValueError, 'different commands'):
            completion_reversal([[1], [2]], [[1], [3]])
        self.assertEqual(completion_reversal([[1], [2, 3]], [[2], [1, 3]]), [1, 2])

    def test_release_after_submit_and_complete_before_next_wave(self):
        snapshot = dict(frame=1, keys=2, gameplay=dict(deaths=0, checkpoints=0, finished=False))
        for width, first in [(4, 5), (8, 2)]:
            with self.subTest(width=width):
                pending, running, held, completed = {}, set(), set(range(1, 6)), []
                calls = []

                def request(op, **args):
                    calls.append(op)
                    if op == 'submit':
                        ident = args['node']
                        self.assertIn(ident, held)
                        self.assertTrue(args['held'])
                        pending[ident] = args['worker']
                        return dict(job=ident, worker=args['worker'])
                    if op == 'release':
                        held.remove(args['node'])
                    if op == 'start':
                        running.add(args['job'])
                    if op == 'wait':
                        ident = args['job']
                        running.remove(ident)
                        completed.append(ident)
                        return dict(worker=pending.pop(ident), state=snapshot, node=ident + 10)

                pool = SearchPool(Mock(request=request), width)
                worlds = [PoolWorld(pool, i, snapshot) for i in range(1, 6)]
                for world in worlds:
                    world.send('step 1 2')
                self.assertFalse(held)
                self.assertEqual(calls, ['submit', 'release'] * 5)
                for world in worlds:
                    self.assertEqual(world.receive().frame, 1)
                self.assertEqual(calls[10:13], ['start', 'wait', 'start'])
                self.assertEqual(completed[0], first)
                self.assertEqual(pool.barriers[0], [first])
                self.assertFalse(pending or running)
                self.assertEqual([w.node for w in worlds], list(range(11, 16)))

    def test_search_comparison_checks_pruning_even_with_same_route(self):
        outcome = dict(
            rounds=[dict(candidates=[], frontier=[1], retained=[1], pruned=[2])], route=['step 1 0']
        )
        other = deepcopy(outcome)
        other['rounds'][0]['pruned'] = []
        with self.assertRaisesRegex(ValueError, r'round 1, pruned\[0\]'):
            compare_searches(outcome, other)


if __name__ == '__main__':
    unittest.main()
