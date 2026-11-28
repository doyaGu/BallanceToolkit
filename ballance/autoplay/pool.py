"""One native control pool shared by the live branches of a solver or refiner."""

from __future__ import annotations

from collections import deque
from dataclasses import dataclass
import json

from .sim import Probe, Sim, _state


class PoolConnection:
    """The coordinator replies to protocol requests in order. Jobs may complete in any order."""

    def __init__(self, process):
        self.process = process
        self.sequence = 0

    def exchange(self, op, **args):
        self.sequence += 1
        data = dict(id=self.sequence, op=op, **args)
        self.process.stdin.write(json.dumps(data, separators=(',', ':')) + '\n')
        self.process.stdin.flush()
        line = self.process.stdout.readline()
        if not line:
            raise ValueError(f'native pool exited before answering {op} #{self.sequence}')
        reply = json.loads(line)
        if reply.get('id') != self.sequence:
            raise ValueError(f'{op}: expected reply #{self.sequence}, received {reply}')
        return reply

    def request(self, op, **args):
        reply = self.exchange(op, **args)
        if not reply['ok']:
            raise ValueError(f'{op}: {reply}')
        return reply

    def reap(self):
        return self.process.wait()

    def close(self):
        try:
            self.request('close')
            self.process.stdin.close()
            if self.process.stdout.read():
                raise ValueError('unexpected output following pool close')
            status = self.reap()
            if status:
                raise RuntimeError(f'native pool exited with status {status}')
        finally:
            self.process.__exit__(None, None, None)


@dataclass
class _Handle:
    """Forks share one immutable native handle until one branch advances."""

    node: int
    references: int = 1


class SimPool(PoolConnection):
    def __init__(self, process, workers):
        super().__init__(process)
        self.workers = workers
        self.branches = 0

    def release(self, handle):
        if handle is not None:
            handle.references -= 1
            if not handle.references:
                self.request('release', node=handle.node)


class PoolSim(Sim):
    """One independently advanceable branch. Send and receive follow the ordinary Sim FIFO."""

    def __init__(self, pool, snapshot, handle=None):
        self.pool = pool
        self.handle = handle
        self.latest = snapshot
        self.state = _state(snapshot)
        self.opening = []
        self.replies = deque()
        self.job = None
        self.closed = False
        pool.branches += 1

    # Replies to this shared pipe must be consumed by job ID via the coordinator.
    response_fd = None

    @property
    def waiting(self):
        return len(self.replies) + (self.job is not None)

    def _accept(self, result):
        previous = self.handle
        self.handle = _Handle(result['node'])
        self.latest = result['state']
        self.pool.release(previous)

    def _finish(self):
        if self.closed:
            raise ValueError('pool branch is closed')
        if self.job is not None:
            job, self.job = self.job, None
            self._accept(self.pool.request('wait', job=job))
            self.replies.append(self.latest)

    def _source(self):
        self._finish()
        if self.handle is None:
            self._accept(self.pool.request('root'))
        return self.handle

    def fork(self):
        source = self._source()
        source.references += 1
        return PoolSim(self.pool, self.latest, source)

    def send(self, command):
        self._finish()
        if self.handle is None:
            self.latest = self.pool.request('setup', command=command)['state']
        elif self.pool.workers > 1:
            self.job = self.pool.request(
                'submit', action='advance', node=self.handle.node, commands=[command]
            )['job']
            return
        else:
            self._accept(self.pool.request('advance', node=self.handle.node, commands=[command]))
        self.replies.append(self.latest)

    def receive_snapshot(self):
        if not self.replies:
            self._finish()
        if not self.replies:
            raise ValueError('branch has no outstanding command')
        reply = self.replies.popleft()
        self.state = _state(reply)
        return reply

    def probe(self, hold, after, keys, points):
        if not keys:
            return []
        source = self._source().node
        pending = deque()
        probes = []
        try:
            for mask in keys:
                commands = [f'lookahead {hold} {after} {mask} {points}']
                if self.pool.workers > 1:
                    job = self.pool.request(
                        'submit', action='probe', node=source, commands=commands
                    )
                    pending.append((mask, job['job']))
                else:
                    reply = self.pool.request('probe', node=source, commands=commands)
                    probes.append(Probe.from_reply(mask, reply['sample']))
            while pending:
                mask, job = pending.popleft()
                reply = self.pool.request('wait', job=job)
                probes.append(Probe.from_reply(mask, reply['sample']))
        finally:
            for _, job in pending:
                self.pool.request('cancel', job=job)
        return probes

    def close(self):
        if self.closed:
            return
        self.closed = True
        try:
            if self.job is not None:
                self.pool.request('cancel', job=self.job)
            self.pool.release(self.handle)
        finally:
            self.handle = self.job = None
            self.replies.clear()
            self.pool.branches -= 1
            if not self.pool.branches:
                self.pool.close()
