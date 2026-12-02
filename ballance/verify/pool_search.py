"""Run the normal sector seeker through the retained-node control pool."""

from __future__ import annotations

from contextlib import closing
import time

from ballance.autoplay.sim import MOST, Sim, read_state as _state
from ballance.verify.checkpoint import observation_digest
from ballance.verify.checkpoint_pool import sector_worker


class PoolWorld:
    """An owning handle implementing the seeker operations for one branch."""

    def __init__(self, pool, handle, snapshot, worker=0):
        self.pool = pool
        self.node = handle
        self.snapshot = snapshot
        self.state = _state(snapshot)
        self.worker = worker
        self.awaiting = False

    def fork(self):
        reply = self.pool.client.request('clone', node=self.node)
        return PoolWorld(self.pool, reply['node'], self.snapshot, self.worker)

    def rebase(self):
        # The single-worker protocol keeps one root; parallel pools accept a move.
        if self.pool.workers > 1:
            self.pool.client.request('root', node=self.node)

    def send(self, command):
        if self.awaiting or self.node is None:
            raise ValueError('branch needs a completed source handle')
        self.awaiting = True
        self.pool.submit(self, command)

    def receive(self):
        if not self.awaiting:
            raise ValueError('branch has no outstanding command')
        self.pool.finish_batch()
        self.awaiting = False
        return self.state

    def run(self, command):
        self.send(command)
        return self.receive()

    def step(self, frames, keys=0):
        return self.run(f'step {min(frames, MOST)} {keys}')

    def close(self):
        if self.node is not None:
            self.pool.client.request('release', node=self.node)
            self.node = None

    def publish(self, result):
        self.node = result['node']
        self.snapshot = result['state']
        self.state = _state(self.snapshot)


class SearchPool:
    def __init__(self, client, workers):
        self.client = client
        self.workers = workers
        self.pending = []
        self.submissions = 0
        self.barriers = []
        self.migrations_requested = 0

    def submit(self, world, command):
        self.submissions += 1
        sequence = self.submissions
        if self.workers == 1:
            result = self.client.request('advance', node=world.node, commands=[command])
            world.close()
            world.publish(result)
            self.barriers.append([sequence])
            return
        worker = (sequence - 1) % self.workers
        self.migrations_requested += worker != world.worker
        reply = self.client.request(
            'submit',
            action='advance',
            worker=worker,
            held=True,
            node=world.node,
            commands=[command],
        )
        if reply['worker'] != worker:
            raise ValueError('scheduler did not use the requested worker')
        # The accepted job now owns everything needed to reconstruct its input.
        world.close()
        world.worker = worker
        self.pending.append((sequence, reply['job'], world))

    def finish_batch(self):
        if not self.pending:
            return
        pending, self.pending = self.pending, []
        # Force distinct first-to-complete jobs at each worker width so every
        # pair of widths exercises a reversed guaranteed completion order.
        if self.workers == 4:
            ordered = pending[::-1]
        elif self.workers == 8:
            ordered = pending[1::2] + pending[::2]
        else:
            shift = (self.workers // 8) % len(pending) if len(pending) > 1 else 0
            if shift == 0 and len(pending) > 1:
                shift = 1
            ordered = pending[shift:] + pending[:shift]
        groups = [ordered[:1]]
        groups.extend(ordered[i : i + self.workers] for i in range(1, len(ordered), self.workers))
        for group in groups:
            for _, job, _ in group:
                self.client.request('start', job=job)
            # This boundary is evidence of completion before the next group can start.
            for _, job, world in group:
                result = self.client.request('wait', job=job)
                if result['worker'] != world.worker:
                    raise ValueError('job completed on a different worker')
                world.publish(result)
            self.barriers.append([sequence for sequence, _, _ in group])


class SearchJournal:
    def __init__(self, root):
        self.ids = {root: 0}
        self.rounds = []
        self.sequence = 0
        self.frontier = {0}

    def merged(self, decisions, holders):
        candidates = []
        retained, pruned = [], []
        for attempt, node in decisions:
            self.sequence += 1
            ident = self.sequence
            if node is not None:
                self.ids[node] = ident
            candidates.append(
                dict(
                    id=ident,
                    parent=self.ids[attempt.parent],
                    label=attempt.label,
                    commands=list(attempt.commands),
                    frame=attempt.sim.state.frame,
                    digest=observation_digest(attempt.sim.snapshot),
                )
            )
            (retained if node is not None and node.held else pruned).append(ident)
        frontier = {self.ids[node] for node in holders}
        self.rounds.append(
            dict(
                candidates=candidates,
                retained=retained,
                pruned=pruned,
                frontier=sorted(frontier),
                replaced=sorted(self.frontier - frontier),
            )
        )
        self.frontier = frontier


def search(nmo, game, folder, level, sector, seed, tries, workers, cache, turn=None):
    # The retail sector solver uses NumPy. Protocol tests can run without it.
    from ballance.autoplay.seek import commands, labels
    from ballance.autoplay.solve import Solver

    solver = Solver(nmo, game, level, folder, log=lambda _: None, turn=turn)
    with sector_worker(
        nmo,
        game,
        folder / 'game',
        level,
        sector,
        workers,
        cache if workers > 1 else None,
    ) as client:
        client.request('setup', command='ivp-state 1', observe=False)
        first = client.request('root')
        pool = SearchPool(client, workers)
        root = PoolWorld(pool, first['node'], first['state'])
        # The native sector solver supplies the terrain guide, candidate generator,
        # settling rules, queue order, cell replacement, and final route selection.
        solver._terrain_search = solver._needs_material_change(sector, root)
        seeker = solver._seeker(sector, solver._bodies(root), root, seed - 1)
        try:
            journal = SearchJournal(seeker.root)
            pool.barriers.clear()
            pool.submissions = pool.migrations_requested = 0
            before = client.request('stats') if workers > 1 else {}
            goal = seeker.seek(tries, on_round=journal.merged)
            if goal is None:
                raise ValueError(f'L{level} S{sector} did not reach its goal within {tries} tries')
            route = commands(goal)
            path = []
            node = goal
            while node.parent is not None:
                path.append(journal.ids[node])
                node = node.parent
            outcome = dict(
                root_digest=observation_digest(first['state']),
                rounds=journal.rounds,
                route=route,
                labels=labels(goal),
                edges=path[::-1],
                frame=goal.state.frame,
            )
            if not any(r['pruned'] for r in journal.rounds) or len(journal.rounds) < 2:
                raise ValueError('search did not exercise multiple rounds and candidate pruning')
        finally:
            seeker.close()
            root.close()
        after = reclaimed_stats(client) if workers > 1 else {}
        if workers > 1:
            if after['handles'] or after['logical_nodes'] != 1 or after['cache_bytes']:
                raise ValueError('search still owns branch handles, nodes or cached children')
            for metric in ('evictions', 'replayed_edges', 'replayed_frames'):
                if after[metric] <= before[metric]:
                    raise ValueError(f'{workers}-worker search did not exercise {metric}')
            if not pool.migrations_requested or not all(
                b['jobs_executed'] > a['jobs_executed']
                for a, b in zip(before['workers'], after['workers'], strict=True)
            ):
                raise ValueError('search did not exercise every worker and migrate a branch')
    return dict(
        outcome=outcome,
        completion_barriers=pool.barriers,
        migrations_requested=pool.migrations_requested,
        before=before,
        after=after,
        peak_process_bytes=client.peak_rss,
    )


def replay(nmo, game, folder, level, sector, outcome):
    candidates = {c['id']: c for rd in outcome['rounds'] for c in rd['candidates']}
    expected_parent = 0
    route = []
    with closing(Sim.start(nmo, game, level, folder, sector)) as game_sim:
        game_sim.send('ivp-state 1')
        state = game_sim.receive_snapshot()
        if observation_digest(state) != outcome['root_digest']:
            raise ValueError('independent replay root diverged')
        for ident in outcome['edges']:
            edge = candidates[ident]
            if edge['parent'] != expected_parent:
                raise ValueError('selected route is discontinuous')
            for command in edge['commands']:
                game_sim.send(command)
                state = game_sim.receive_snapshot()
                route.append(command)
            if observation_digest(state) != edge['digest']:
                raise ValueError(f'independent replay diverged at candidate {ident}')
            expected_parent = ident
        if state['frame'] != outcome['frame'] or route != outcome['route'] or not route:
            raise ValueError('independent replay did not reach the selected frame')
    return dict(frame=state['frame'], digest=observation_digest(state), edges=outcome['edges'])


def reclaimed_stats(client):
    deadline = time.monotonic() + 10
    while True:
        stats = client.request('stats')
        if not stats['pending_reclaims']:
            return stats
        if time.monotonic() > deadline:
            pending = stats['pending_reclaims']
            raise ValueError(f'physical node reclamation stalled with {pending} nodes pending')
        time.sleep(0.01)


def lifecycle(nmo, game, folder, level, sector, workers, cache):
    with sector_worker(nmo, game, folder, level, sector, workers, cache) as client:
        client.request('setup', command='ivp-state 1', observe=False)
        root = client.request('root')['node']
        baseline = client.request('stats')
        phases = {}
        for cancel in (False, True):
            leaf = client.request('advance', node=root, commands=['step 1 1'], worker=0)['node']
            job = client.request(
                'submit',
                action='advance',
                node=leaf,
                commands=['step 1 0'],
                worker=1,
                held=True,
            )['job']
            client.request('release', node=leaf)
            client.request('restore', node=leaf, expected_error='stale_node')
            held = client.request('stats')
            if (held['handles'], held['logical_nodes'], held['jobs'], held['held']) != (
                baseline['handles'],
                baseline['logical_nodes'] + 1,
                baseline['jobs'] + 1,
                1,
            ):
                raise ValueError('held job did not retain its released source')
            if cancel:
                client.request('cancel', job=job)
                client.request('wait', job=job, expected_error='stale_job')
            else:
                client.request('start', job=job)
                result = client.request('wait', job=job)
                expected = client.request(
                    'probe',
                    node=root,
                    commands=['step 1 1', 'step 1 0'],
                    worker=0,
                )
                if result['state'] != expected['state']:
                    raise ValueError('accepted job lost its released source')
                client.request('release', node=result['node'])
            final = reclaimed_stats(client)
            for key in (
                'handles',
                'logical_nodes',
                'jobs',
                'held',
                'queued',
                'running',
                'completed',
                'cache_bytes',
                'cached_nodes',
            ):
                if final[key] != baseline[key]:
                    raise ValueError(f'{key} not reclaimed after {"cancel" if cancel else "wait"}')
            phases['cancel' if cancel else 'complete'] = dict(held=held, reclaimed=final)
        if final['cancelled'] != baseline['cancelled'] + 1:
            raise ValueError('cancelled job was not counted')
        client.request('release', node=root)
        released = client.request('stats')
        if released['handles'] != 0:
            raise ValueError('session still owns caller handles')
    return dict(
        baseline=baseline, phases=phases, released=released, peak_process_bytes=client.peak_rss
    )


def compare_searches(reference, other):
    if reference == other:
        return
    for number, (left, right) in enumerate(zip(reference['rounds'], other['rounds']), 1):
        for key in ('candidates', 'retained', 'pruned', 'frontier', 'replaced'):
            if left[key] != right[key]:
                differing = next(
                    (i for i, (a, b) in enumerate(zip(left[key], right[key])) if a != b),
                    min(len(left[key]), len(right[key])),
                )
                raise ValueError(f'search diverged at round {number}, {key}[{differing}]')
    raise ValueError('searches differed in round count, initial world or selected route')


def completion_reversal(first, second):
    """Find jobs ordered oppositely by actual, non-overlapping completion waves."""

    def index(waves):
        return {candidate: i for i, wave in enumerate(waves) for candidate in wave}

    order = index(second)
    if order.keys() != index(first).keys():
        raise ValueError('different commands were submitted')
    # A reversal is witnessed by a previous first-run wave whose member is
    # strictly later in the second run than a member of the current wave.
    latest = None
    for wave in first:
        for candidate in wave:
            if latest is not None and order[latest] > order[candidate]:
                return [latest, candidate]
        last_in_second = max(wave, key=order.__getitem__)
        if latest is None or order[last_in_second] > order[latest]:
            latest = last_in_second
    raise ValueError('no change in guaranteed job completion order')
