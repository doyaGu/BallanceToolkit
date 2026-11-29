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
        self.broken = False
        self.closed = False

    def exchange(self, op, **args):
        self.sequence += 1
        data = dict(id=self.sequence, op=op, **args)
        try:
            self.process.stdin.write(json.dumps(data, separators=(',', ':')) + '\n')
            self.process.stdin.flush()
            line = self.process.stdout.readline()
        except OSError:
            self.broken = True
            raise
        if not line:
            self.broken = True
            raise ValueError(f'native pool exited before answering {op} #{self.sequence}')
        try:
            reply = json.loads(line)
        except ValueError:
            self.broken = True
            raise
        if reply.get('id') != self.sequence:
            self.broken = True
            raise ValueError(f'{op}: expected reply #{self.sequence}, received {reply}')
        return reply

    def request(self, op, **args):
        reply = self.exchange(op, **args)
        if not reply['ok']:
            if reply.get('error') in ('worker_retired', 'pool_unavailable', 'rollback_failed'):
                self.broken = True
            raise ValueError(f'{op}: {reply}')
        return reply

    def reap(self):
        return self.process.wait()

    def close(self):
        if self.closed:
            return
        self.closed = True
        if self.process is None:
            return
        failed = self.broken
        try:
            if not self.broken:
                self.request('close')
                if self.process.stdin is not None:
                    self.process.stdin.close()
                if self.process.stdout is not None and self.process.stdout.read():
                    raise ValueError('unexpected output following pool close')
                status = self.reap()
                if status:
                    raise RuntimeError(f'native pool exited with status {status}')
            else:
                if self.process.poll() is None:
                    self.process.kill()
                self.reap()
        except BaseException:
            failed = True
            raise
        finally:
            if failed and self.process.poll() is None:
                self.process.kill()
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
            if not handle.references and not self.broken:
                try:
                    self.request('release', node=handle.node)
                except (OSError, ValueError, RuntimeError):
                    self.broken = True
                    raise


class PoolSim(Sim):
    """One independently advanceable branch. Send and receive follow the ordinary Sim FIFO."""

    def __init__(self, pool, snapshot, handle=None):
        self.pool = pool
        self.handle = handle
        self.latest = snapshot
        self.state = _state(snapshot)
        self.opening = []
        self.replies = deque()
        self.queued = deque()
        self.job = None
        self.closed = False
        pool.branches += 1

    # Replies to this shared pipe must be consumed by job ID via the coordinator.
    response_fd = None

    @property
    def waiting(self):
        return len(self.replies) + (self.job is not None) + len(self.queued)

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

    def _submit_next(self):
        if self.job is None and self.queued:
            command = self.queued.popleft()
            if self.handle is None:
                self.latest = self.pool.request('setup', command=command)['state']
                self.replies.append(self.latest)
            elif self.pool.workers > 1:
                self.job = self.pool.request(
                    'submit', action='advance', node=self.handle.node, commands=[command]
                )['job']
            else:
                self._accept(
                    self.pool.request('advance', node=self.handle.node, commands=[command])
                )
                self.replies.append(self.latest)

    def _drain(self):
        self._finish()
        while self.queued:
            self._submit_next()
            self._finish()

    def _source(self):
        self._drain()
        if self.handle is None:
            self._accept(self.pool.request('root'))
        return self.handle

    def rebase(self):
        """Make this state every worker's encoding root for the copies that follow.

        Earlier roots stay installed until no live branch or job still needs them.
        """
        if self.pool.workers > 1:
            self.pool.request('root', node=self._source().node)

    def fork(self):
        source = self._source()
        source.references += 1
        return PoolSim(self.pool, self.latest, source)

    def send(self, command):
        if self.closed:
            raise ValueError('pool branch is closed')
        if self.handle is None:
            self._drain()
            self.latest = self.pool.request('setup', command=command)['state']
            self.replies.append(self.latest)
        elif self.pool.workers > 1:
            if self.job is None and not self.queued:
                self.job = self.pool.request(
                    'submit', action='advance', node=self.handle.node, commands=[command]
                )['job']
            else:
                self.queued.append(command)
        else:
            self._drain()
            self._accept(self.pool.request('advance', node=self.handle.node, commands=[command]))
            self.replies.append(self.latest)

    def receive_snapshot(self):
        if not self.replies:
            self._finish()
            if not self.replies and self.queued:
                self._submit_next()
                self._finish()
        if not self.replies:
            raise ValueError('branch has no outstanding command')
        reply = self.replies.popleft()
        self.state = _state(reply)
        # Keep the next pipelined command in flight on the pool immediately.
        if self.job is None and self.queued:
            self._submit_next()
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
                if self.pool.broken:
                    break
                try:
                    self.pool.request('cancel', job=job)
                except (OSError, ValueError, RuntimeError):
                    self.pool.broken = True
                    break
        return probes

    def close(self):
        if self.closed:
            return
        self.closed = True
        was_broken = self.pool.broken
        job, handle = self.job, self.handle
        self.handle = self.job = None
        self.replies.clear()
        self.queued.clear()
        error = None
        try:
            if job is not None and not self.pool.broken:
                try:
                    self.pool.request('cancel', job=job)
                except (OSError, ValueError, RuntimeError) as exc:
                    self.pool.broken = True
                    error = exc
            try:
                self.pool.release(handle)
            except (OSError, ValueError, RuntimeError) as exc:
                self.pool.broken = True
                if error is None:
                    error = exc
        finally:
            self.pool.branches -= 1
            if not self.pool.branches:
                try:
                    self.pool.close()
                except BaseException:
                    if error is None and not was_broken:
                        raise
        if error is not None and not was_broken:
            raise error
