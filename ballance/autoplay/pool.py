"""One native control pool shared by the live branches of a solver or refiner."""

from __future__ import annotations

from collections import deque
from dataclasses import dataclass
import json
import os
import sys

from ..runtime.control import MOST, Probe, State, read_state as _state
from .steer import SteerPoint, format_points


class JobFailed(ValueError):
    """A pool job the game answered with an error; error names it."""

    def __init__(self, item: dict) -> None:
        super().__init__(f'wait_any: {item}')
        self.error = item.get('error')


_encode_json = json.JSONEncoder(separators=(',', ':')).encode
_decode_json = json.JSONDecoder().decode
_BODIES_OPS = frozenset(('wait_any', 'setup', 'root', 'advance', 'advance_tree', 'probe'))


def _decode_reply_defer_bodies(line: str) -> dict:
    """Decode a pool JSON reply while leaving large 'bodies' arrays as raw JSON strings."""
    marker = '"bodies":['
    idx = line.find(marker)
    if idx < 0:
        return _decode_json(line)
    parts: list[str] = []
    raw_bodies: list[str] = []
    pos = 0
    n = len(line)
    while idx >= 0:
        start = idx + 9  # points at '['
        if start + 1 >= n:
            return _decode_json(line)
        nxt = line[start + 1]
        if nxt == ']':
            end = start + 2
            raw = '[]'
        elif nxt == '[':
            close = line.find(']]', start + 1)
            if close < 0:
                return _decode_json(line)
            end = close + 2
            if end >= n or line[end] not in ',}':
                return _decode_json(line)
            raw = line[start:end]
            if '\\' in raw or (raw.count('"') & 1):
                return _decode_json(line)
        else:
            return _decode_json(line)
        parts.append(line[pos:start])
        parts.append(str(len(raw_bodies)))
        raw_bodies.append(raw)
        pos = end
        idx = line.find(marker, pos)
    parts.append(line[pos:])
    try:
        reply = _decode_json(''.join(parts))
    except ValueError:
        return _decode_json(line)
    if not isinstance(reply, dict):
        return _decode_json(line)
    attached = 0
    st = reply.get('state')
    if isinstance(st, dict):
        b = st.get('bodies')
        if isinstance(b, int) and 0 <= b < len(raw_bodies):
            st['bodies'] = raw_bodies[b]
            attached += 1
    results = reply.get('results')
    if isinstance(results, list):
        for item in results:
            if isinstance(item, dict):
                st = item.get('state')
                if isinstance(st, dict):
                    b = st.get('bodies')
                    if isinstance(b, int) and 0 <= b < len(raw_bodies):
                        st['bodies'] = raw_bodies[b]
                        attached += 1
    if attached != len(raw_bodies):
        return _decode_json(line)
    return reply


class PoolConnection:
    """The coordinator replies to protocol requests in order. Jobs may complete in any order."""

    _defer_bodies = False

    def __init__(self, process):
        self.process = process
        self.sequence = 0
        self.broken = False
        self.closed = False

    def exchange(self, op, **args):
        if op == 'status' and getattr(self, '_pending_releases', None):
            self._flush_releases()
        self.sequence += 1
        data = dict(id=self.sequence, op=op, **args)
        try:
            self.process.stdin.write(_encode_json(data) + '\n')
            self.process.stdin.flush()
            line = self.process.stdout.readline()
        except OSError:
            self.broken = True
            raise
        if not line:
            self.broken = True
            raise ValueError(f'native pool exited before answering {op} #{self.sequence}')
        try:
            reply = (
                _decode_reply_defer_bodies(line)
                if (self._defer_bodies and op in _BODIES_OPS)
                else _decode_json(line)
            )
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



class MeasuredConnection(PoolConnection):
    """A pool connection that keeps the worker's peak memory once it is closed."""

    peak_rss = None

    def close(self):
        if sys.platform == 'win32' and not self.closed and self.process is not None:
            self.peak_rss = _windows_peak_working_set(self.process.pid)
        super().close()

    def reap(self):
        if hasattr(os, 'wait4'):
            _, status, usage = os.wait4(self.process.pid, 0)
            self.process.returncode = os.waitstatus_to_exitcode(status)
            self.peak_rss = usage.ru_maxrss * (1 if sys.platform == 'darwin' else 1024)
        return self.process.wait()


def _windows_peak_working_set(pid):
    """Read the kernel's working-set high-water mark while the worker is still alive."""
    import ctypes
    from ctypes import wintypes

    class ProcessMemoryCounters(ctypes.Structure):
        _fields_ = [
            ('cb', wintypes.DWORD),
            ('PageFaultCount', wintypes.DWORD),
            ('PeakWorkingSetSize', ctypes.c_size_t),
            ('WorkingSetSize', ctypes.c_size_t),
            ('QuotaPeakPagedPoolUsage', ctypes.c_size_t),
            ('QuotaPagedPoolUsage', ctypes.c_size_t),
            ('QuotaPeakNonPagedPoolUsage', ctypes.c_size_t),
            ('QuotaNonPagedPoolUsage', ctypes.c_size_t),
            ('PagefileUsage', ctypes.c_size_t),
            ('PeakPagefileUsage', ctypes.c_size_t),
        ]

    kernel = ctypes.WinDLL('kernel32', use_last_error=True)
    kernel.OpenProcess.argtypes = (wintypes.DWORD, wintypes.BOOL, wintypes.DWORD)
    kernel.OpenProcess.restype = wintypes.HANDLE
    kernel.CloseHandle.argtypes = (wintypes.HANDLE,)
    kernel.CloseHandle.restype = wintypes.BOOL
    kernel.K32GetProcessMemoryInfo.argtypes = (
        wintypes.HANDLE,
        ctypes.POINTER(ProcessMemoryCounters),
        wintypes.DWORD,
    )
    kernel.K32GetProcessMemoryInfo.restype = wintypes.BOOL
    query_limited_information = 0x1000
    handle = kernel.OpenProcess(query_limited_information, False, pid)
    if not handle:
        raise ctypes.WinError(ctypes.get_last_error())
    try:
        counters = ProcessMemoryCounters()
        counters.cb = ctypes.sizeof(counters)
        if not kernel.K32GetProcessMemoryInfo(handle, ctypes.byref(counters), counters.cb):
            raise ctypes.WinError(ctypes.get_last_error())
        if not counters.PeakWorkingSetSize:
            raise RuntimeError('the live worker reported an empty peak working set')
        return counters.PeakWorkingSetSize
    finally:
        kernel.CloseHandle(handle)



@dataclass
class _Handle:
    """Forks share one immutable native handle until one branch advances."""

    node: int
    references: int = 1


class SimPool(PoolConnection):
    _RELEASE_FLUSH_THRESHOLD = 128
    _defer_bodies = True

    def __init__(self, process, workers):
        super().__init__(process)
        self.workers = workers
        self.branches = 0
        self._pending_releases: list[int] = []
        self._supports_bodies_flag = True
        self.advance_tree = workers == 1

    def _flush_releases(self, extra_nodes=()):
        pending = getattr(self, '_pending_releases', None)
        if pending:
            nodes = list(pending)
            pending.clear()
            if extra_nodes:
                nodes.extend(extra_nodes)
        else:
            nodes = list(extra_nodes)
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

    def release(self, handle):
        if handle is not None:
            handle.references -= 1
            if not handle.references and not self.broken:
                self._flush_releases((handle.node,))

    def release_many(self, handles, *, defer: bool = False):
        nodes = []
        for handle in handles:
            if handle is None:
                continue
            handle.references -= 1
            if not handle.references:
                nodes.append(handle.node)
        if not nodes:
            return
        pending = getattr(self, '_pending_releases', None)
        if defer and pending is not None:
            pending.extend(nodes)
            if len(pending) >= self._RELEASE_FLUSH_THRESHOLD:
                self._flush_releases()
            return
        self._flush_releases(nodes)

    def close(self):
        if not self.closed and not self.broken and getattr(self, '_pending_releases', None):
            try:
                self._flush_releases()
            except Exception:
                pass
        super().close()

    def submit_batch(self, items):
        if not items:
            return []
        has_bodies = any('bodies' in item for item in items)
        if has_bodies:
            if not getattr(self, '_supports_bodies_flag', True):
                items = [{k: v for k, v in item.items() if k != 'bodies'} for item in items]
            else:
                try:
                    return self.request('submit_batch', items=items)['jobs']
                except ValueError as exc:
                    if not self.broken and "'invalid_request'" in str(exc):
                        self._supports_bodies_flag = False
                        items = [{k: v for k, v in item.items() if k != 'bodies'} for item in items]
                        return self.request('submit_batch', items=items)['jobs']
                    raise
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

    def submit_sims(self, pairs, *, bodies: bool = True):
        """Submit the next advance command for each idle PoolSim in one batch RPC."""
        if not pairs:
            return
        if self.workers <= 1:
            for sim, command in pairs:
                sim.send(command)
            return
        batch = []
        batched = set()
        deferred = []
        for sim, command in pairs:
            if sim.closed:
                raise ValueError('pool branch is closed')
            if sim.handle is not None and sim.job is None and id(sim) not in batched:
                batched.add(id(sim))
                batch.append((sim, command))
            elif id(sim) in batched:
                deferred.append((sim, command))
            else:
                sim.send(command)
        if not batch:
            return
        use_omit = not bodies and getattr(self, '_supports_bodies_flag', True)
        items = [
            (
                dict(action='advance', node=sim.handle.node, commands=[command], bodies=False)
                if use_omit
                else dict(action='advance', node=sim.handle.node, commands=[command])
            )
            for sim, command in batch
        ]
        jobs = self.submit_batch(items)
        for (sim, _), entry in zip(batch, jobs):
            sim.job = entry['job']
        for sim, command in deferred:
            sim.queued.append(command)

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
        pending = getattr(self, '_pending_releases', None)
        for item in results:
            sim = by_job[item['job']]
            sim.job = None
            if not item['ok']:
                completed.append((sim, JobFailed(item)))
                continue
            previous = sim.handle
            sim.handle = _Handle(item['node'])
            sim.latest = item['state']
            sim.replies.append(sim.latest)
            if previous is not None:
                previous.references -= 1
                if not previous.references:
                    if pending is not None:
                        pending.append(previous.node)
                    else:
                        to_release.append(previous.node)
            completed.append((sim, None))
        if to_release:
            self._flush_releases(to_release)
        elif pending and len(pending) >= self._RELEASE_FLUSH_THRESHOLD:
            self._flush_releases()
        return completed

    def close_many(self, sims, *, defer: bool = False):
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
        defer_release = defer and self.branches > len(closing)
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
                self.release_many([handle for _, handle in closing], defer=defer_release)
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

    def probe_many(self, requests):
        """Run many (sim, hold, after, keys, points) probe batches in a single pool batch RPC.

        Each request returns its own list[Probe] in exact input request and key order.
        """
        if not requests:
            return []
        source_nodes = {}
        resolved = []
        for sim, hold, after, keys, points in requests:
            if sim.pool is not self:
                raise ValueError('probe_many: sim belongs to a different pool')
            sid = id(sim)
            node = source_nodes.get(sid)
            if node is None:
                node = sim._source().node
                source_nodes[sid] = node
            key_list = list(keys)
            resolved.append((node, hold, after, key_list, points))
        results = [[] for _ in resolved]
        if self.workers <= 1:
            for req_idx, (node, hold, after, key_list, points) in enumerate(resolved):
                results[req_idx] = [
                    Probe.from_reply(
                        mask,
                        self.request(
                            'probe',
                            node=node,
                            commands=[f'lookahead {hold} {after} {mask} {points}'],
                        )['sample'],
                    )
                    for mask in key_list
                ]
            return results
        items = []
        meta = []
        for req_idx, (node, hold, after, key_list, points) in enumerate(resolved):
            results[req_idx] = [None] * len(key_list)
            for key_idx, mask in enumerate(key_list):
                items.append(dict(
                    action='probe',
                    node=node,
                    commands=[f'lookahead {hold} {after} {mask} {points}'],
                ))
                meta.append((req_idx, key_idx, mask))
        if not items:
            return results
        jobs = self.submit_batch(items)
        pending = {
            entry['job']: slot
            for slot, entry in zip(meta, jobs)
        }
        try:
            while pending:
                batch = self.wait_any(list(pending))
                first_error = None
                for item in batch:
                    req_idx, key_idx, mask = pending.pop(item['job'])
                    if not item['ok']:
                        if first_error is None:
                            first_error = ValueError(f'probe: {item}')
                    else:
                        results[req_idx][key_idx] = Probe.from_reply(mask, item['sample'])
                if first_error is not None:
                    raise first_error
        finally:
            for job in pending:
                if self.broken:
                    break
                try:
                    self.request('cancel', job=job)
                except (OSError, ValueError, RuntimeError):
                    self.broken = True
                    break
        return results

    def probe_commands_many(self, requests, *, bodies: bool = True):
        """Run many (sim, commands) speculative probes in one pool batch RPC.

        Each request executes commands against the branch's current state without
        capturing a child node or evicting the worker's LRU cache, returning a
        State object in exact input request order.
        """
        if not requests:
            return []
        source_nodes = {}
        resolved = []
        for sim, cmds in requests:
            if sim.pool is not self:
                raise ValueError('probe_commands_many: sim belongs to a different pool')
            cmd_list = list(cmds)
            if not cmd_list:
                raise ValueError('probe_commands_many: commands must not be empty')
            sid = id(sim)
            node = source_nodes.get(sid)
            if node is None:
                node = sim._source().node
                source_nodes[sid] = node
            resolved.append((node, cmd_list))
        if self.workers <= 1:
            out = []
            for node, cmd_list in resolved:
                if not bodies and getattr(self, '_supports_bodies_flag', True):
                    try:
                        reply = self.request('probe', node=node, commands=cmd_list, bodies=False)
                    except ValueError as exc:
                        if not self.broken and "'invalid_request'" in str(exc):
                            self._supports_bodies_flag = False
                            reply = self.request('probe', node=node, commands=cmd_list)
                        else:
                            raise
                else:
                    reply = self.request('probe', node=node, commands=cmd_list)
                out.append(_state(reply['state']))
            return out
        use_omit = not bodies and getattr(self, '_supports_bodies_flag', True)
        items = [
            (
                dict(action='probe', node=node, commands=cmd_list, bodies=False)
                if use_omit
                else dict(action='probe', node=node, commands=cmd_list)
            )
            for node, cmd_list in resolved
        ]
        results = [None] * len(resolved)
        jobs = self.submit_batch(items)
        pending = {
            entry['job']: req_idx
            for req_idx, entry in enumerate(jobs)
        }
        try:
            while pending:
                batch = self.wait_any(list(pending))
                first_error = None
                for item in batch:
                    req_idx = pending.pop(item['job'])
                    if not item['ok']:
                        if first_error is None:
                            first_error = ValueError(f'probe: {item}')
                    else:
                        results[req_idx] = _state(item['state'])
                if first_error is not None:
                    raise first_error
        finally:
            for job in pending:
                if self.broken:
                    break
                try:
                    self.request('cancel', job=job)
                except (OSError, ValueError, RuntimeError):
                    self.broken = True
                    break
        return results


class PoolSim:
    """One independently advanceable branch. Send and receive follow the ordinary Sim FIFO."""

    def __init__(self, pool, snapshot, handle=None, *, state=None):
        self.pool = pool
        self.handle = handle
        self.latest = snapshot
        self.state = _state(snapshot) if state is None else state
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
            self.pool._flush_releases()
            reply = self.pool.exchange('root', node=self._source().node)
            if not reply['ok']:
                err = reply.get('error')
                if err == 'root_limit':
                    return
                if err in ('worker_retired', 'pool_unavailable', 'rollback_failed'):
                    self.pool.broken = True
                raise ValueError(f'root: {reply}')

    def fork(self):
        source = self._source()
        source.references += 1
        return PoolSim(self.pool, self.latest, source, state=self.state)

    def try_fork_tree(self, commands: list[str]) -> list[PoolSim] | None:
        """Expand one decision boundary, or return None for the scalar path.

        Identical inputs share an immutable handle, never a reply queue. The
        seeker must still score each occurrence, in its original order.
        """
        if not self.pool.advance_tree or not 2 <= len(commands) <= 512:
            return None
        source = self._source()
        unique = list(dict.fromkeys(commands))
        reply = self.pool.exchange('advance_tree', node=source.node, levels=[unique])
        if not reply['ok']:
            error = reply.get('error')
            if error == 'unknown_operation':
                self.pool.advance_tree = False
                return None
            if error in ('worker_retired', 'pool_unavailable', 'rollback_failed'):
                self.pool.broken = True
            raise ValueError(f'advance_tree: {reply}')
        results = reply['results']
        if len(results) != len(unique):
            self.pool.broken = True
            raise ValueError('advance_tree: incomplete frontier')
        handles = {
            cmd: (_Handle(result['node'], 0), result['state'])
            for cmd, result in zip(unique, results)
        }
        children = []
        for cmd in commands:
            handle, snapshot = handles[cmd]
            handle.references += 1
            child = PoolSim(self.pool, snapshot, handle, state=self.state)
            child.replies.append(snapshot)
            children.append(child)
        return children

    def fork_and_submit_many_seqs(self, command_seqs, *, bodies: bool = True):
        """Fork one child per non-empty command sequence, running each in one C advance job."""
        if not command_seqs:
            return []
        normalized = [list(seq) for seq in command_seqs]
        for seq in normalized:
            if not seq:
                raise ValueError('fork_and_submit_many_seqs: command sequence must not be empty')
        source = self._source()
        if self.pool.workers <= 1:
            children = []
            try:
                for seq in normalized:
                    child = self.fork()
                    children.append(child)
                    for cmd in seq[:-1]:
                        child.run(cmd)
                    child.send(seq[-1])
            except BaseException:
                self.pool.close_many(children)
                raise
            return children
        use_omit = not bodies and getattr(self.pool, '_supports_bodies_flag', True)
        items = [
            (
                dict(action='advance', node=source.node, commands=seq, bodies=False)
                if use_omit
                else dict(action='advance', node=source.node, commands=seq)
            )
            for seq in normalized
        ]
        jobs = self.pool.submit_batch(items)
        source.references += len(jobs)
        children = []
        for entry in jobs:
            child = PoolSim(self.pool, self.latest, source, state=self.state)
            child.job = entry['job']
            children.append(child)
        return children

    def fork_and_submit_many(self, commands_list, *, bodies: bool = True):
        """Fork one child per command and launch all of them in a single batch RPC."""
        return self.fork_and_submit_many_seqs(
            [[command] for command in commands_list], bodies=bodies,
        )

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

    def receive(self) -> State:
        self.receive_snapshot()
        return self.state

    def send_step(self, frames: int, keys: int = 0) -> None:
        self.send(f'step {min(frames, MOST)} {keys}')

    def send_steer(self, points: list[SteerPoint], frames: int, passing: bool = False) -> None:
        self.send(f'steer {min(frames, MOST)} {int(passing)} {format_points(points)}')

    def step(self, frames: int, keys: int = 0) -> State:
        self.send_step(frames, keys)
        return self.receive()

    def steer(self, points: list[SteerPoint], frames: int, passing: bool = False) -> State:
        self.send_steer(points, frames, passing)
        return self.receive()

    def run(self, command: str) -> State:
        self.send(command)
        return self.receive()

    def probe(self, hold, after, keys, points):
        if not keys:
            return []
        return self.pool.probe_many([(self, hold, after, keys, points)])[0]

    def run_many(self, commands):
        """Execute a non-empty command sequence in one pool advance job and return final State."""
        cmd_list = list(commands)
        if not cmd_list:
            return self.state
        if self.closed:
            raise ValueError('pool branch is closed')
        source = self._source()
        if self.pool.workers <= 1:
            result = self.pool.request('advance', node=source.node, commands=cmd_list)
            self._accept(result)
            self.state = _state(self.latest)
            return self.state
        job = self.pool.request(
            'submit', action='advance', node=source.node, commands=cmd_list,
        )['job']
        self.job = job
        try:
            result = self.pool.request('wait', job=job)
        finally:
            self.job = None
        self._accept(result)
        self.state = _state(self.latest)
        return self.state

    def close(self):
        self.pool.close_many([self])
