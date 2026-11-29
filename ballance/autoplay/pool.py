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

    def release_many(self, handles):
        nodes = []
        for handle in handles:
            if handle is None:
                continue
            handle.references -= 1
            if not handle.references:
                nodes.append(handle.node)
        if not nodes or self.broken:
            return
        try:
            if len(nodes) == 1:
                self.request('release', node=nodes[0])
            else:
                self.request('release_batch', nodes=nodes)
        except (OSError, ValueError, RuntimeError):
            self.broken = True
            raise

    def submit_batch(self, items):
        if not items:
            return []
        return self.request('submit_batch', items=items)['jobs']

    def wait_any(self, jobs):
        if not jobs:
            return []
        results = self.request('wait_any', jobs=jobs)['results']
        for item in results:
            if not item['ok'] and item.get('error') in (
                'worker_retired', 'pool_unavailable', 'rollback_failed',
            ):
                self.broken = True
        return results

    def submit_sims(self, pairs):
        """Submit the next advance command for each idle PoolSim in one batch RPC."""
        if not pairs:
            return
        if self.workers <= 1:
            for sim, command in pairs:
                sim.send(command)
            return
        batch = []
        for sim, command in pairs:
            if sim.closed:
                raise ValueError('pool branch is closed')
            if sim.handle is not None and sim.job is None:
                batch.append((sim, command))
            else:
                sim.send(command)
        if not batch:
            return
        items = [
            dict(action='advance', node=sim.handle.node, commands=[command])
            for sim, command in batch
        ]
        jobs = self.submit_batch(items)
        for (sim, _), entry in zip(batch, jobs):
            sim.job = entry['job']

    def wait_sims(self, sims):
        """Wait until at least one PoolSim's active job finishes; return (sim, error) pairs."""
        by_job = {}
        for sim in sims:
            if sim.closed:
                raise ValueError('pool branch is closed')
            if sim.job is not None:
                by_job[sim.job] = sim
        if not by_job:
            return []
        results = self.wait_any(list(by_job))
        completed = []
        to_release = []
        for item in results:
            sim = by_job[item['job']]
            sim.job = None
            if not item['ok']:
                completed.append((sim, ValueError(f"wait_any: {item}")))
                continue
            previous = sim.handle
            sim.handle = _Handle(item['node'])
            sim.latest = item['state']
            sim.replies.append(sim.latest)
            if previous is not None:
                to_release.append(previous)
            completed.append((sim, None))
        if to_release:
            self.release_many(to_release)
        return completed

    def close_many(self, sims):
        """Close several branches of this pool using one batched handle release."""
        closing = []
        for sim in sims:
            if sim.closed:
                continue
            sim.closed = True
            job, handle = sim.job, sim.handle
            sim.handle = sim.job = None
            sim.replies.clear()
            sim.queued.clear()
            closing.append((job, handle))
        if not closing:
            return
        was_broken = self.broken
        error = None
        try:
            for job, _ in closing:
                if job is not None and not self.broken:
                    try:
                        self.request('cancel', job=job)
                    except (OSError, ValueError, RuntimeError) as exc:
                        self.broken = True
                        if error is None:
                            error = exc
            try:
                self.release_many([handle for _, handle in closing])
            except (OSError, ValueError, RuntimeError) as exc:
                self.broken = True
                if error is None:
                    error = exc
        finally:
            self.branches -= len(closing)
            if not self.branches:
                try:
                    self.close()
                except BaseException:
                    if error is None and not was_broken:
                        raise
        if error is not None and not was_broken:
            raise error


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

    def fork_and_submit_many(self, commands_list):
        """Fork one child per command and launch all of them in a single batch RPC."""
        if not commands_list:
            return []
        source = self._source()
        if self.pool.workers <= 1:
            children = []
            try:
                for command in commands_list:
                    child = self.fork()
                    children.append(child)
                    child.send(command)
            except BaseException:
                self.pool.close_many(children)
                raise
            return children
        items = [
            dict(action='advance', node=source.node, commands=[command])
            for command in commands_list
        ]
        jobs = self.pool.submit_batch(items)
        source.references += len(jobs)
        children = []
        for entry in jobs:
            child = PoolSim(self.pool, self.latest, source)
            child.job = entry['job']
            children.append(child)
        return children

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
        if self.pool.workers <= 1:
            return [
                Probe.from_reply(
                    mask,
                    self.pool.request(
                        'probe',
                        node=source,
                        commands=[f'lookahead {hold} {after} {mask} {points}'],
                    )['sample'],
                )
                for mask in keys
            ]
        items = [
            dict(
                action='probe',
                node=source,
                commands=[f'lookahead {hold} {after} {mask} {points}'],
            )
            for mask in keys
        ]
        jobs = self.pool.submit_batch(items)
        pending = {entry['job']: (idx, mask) for idx, (mask, entry) in enumerate(zip(keys, jobs))}
        probes = [None] * len(keys)
        try:
            while pending:
                results = self.pool.wait_any(list(pending))
                first_error = None
                for item in results:
                    idx, mask = pending.pop(item['job'])
                    if not item['ok']:
                        if first_error is None:
                            first_error = ValueError(f'probe: {item}')
                    else:
                        probes[idx] = Probe.from_reply(mask, item['sample'])
                if first_error is not None:
                    raise first_error
        finally:
            for job in pending:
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
