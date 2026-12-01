"""Native checkpoint pool protocol and the common sector opening used in validation."""

from contextlib import contextmanager
import json
import os
import sys
from time import perf_counter_ns

from ballance.autoplay.pool import PoolConnection
from ballance.autoplay.sim import launch_control
from ballance.verify.checkpoint import observation_digest, read_node_inventory
from ballance.verify.checkpoint_benchmark import (
    check_inventory_counts,
    distribution,
    windows_peak_working_set,
)
from ballance.verify.play import steer_from


class Client(PoolConnection):
    """Also collect the benchmark process high-water mark through shutdown."""

    peak_rss = None

    def request(self, op, *, expected_error=None, **args):
        if expected_error is None:
            return super().request(op, **args)
        reply = self.exchange(op, **args)
        if reply['ok'] or reply.get('error') != expected_error:
            raise ValueError(f'{op}: expected {expected_error}, received {reply}')
        return reply

    def close(self):
        if sys.platform == 'win32':
            self.peak_rss = windows_peak_working_set(self.process.pid)
        super().close()

    def reap(self):
        if hasattr(os, 'wait4'):
            _, status, usage = os.wait4(self.process.pid, 0)
            self.process.returncode = os.waitstatus_to_exitcode(status)
            self.peak_rss = usage.ru_maxrss * (1 if sys.platform == 'darwin' else 1024)
        return self.process.wait()


@contextmanager
def sector_worker(nmo, game, folder, level, sector, workers=1, cache=None):
    with launch_control(
        nmo,
        game,
        level,
        folder,
        sector,
        region=True,
        pool=workers,
        pool_cache=cache,
    ) as process:
        worker = Client(process)
        try:
            target = steer_from(sector)
            frame = worker.request('setup')['state']['frame']
            while frame < target:
                state = worker.request('setup', command=f'step {target - frame} 0')['state']
                if state['frame'] <= frame:
                    raise ValueError('opening made no progress')
                frame = state['frame']
            worker.request('setup', command='bodies 2', observe=False)
            yield worker
            worker.close()
        finally:
            if process.poll() is None:
                process.kill()
                process.wait()


def migrate_inventory(nmo, game, folder, workers, cache):
    """Move every edge of the fixed Level 1/6 tree away from its publishing worker."""
    groups, expected = read_node_inventory()
    sectors = []
    for (level, sector), rows in groups.items():
        parents = {}
        samples = []
        with sector_worker(
            nmo, game, folder / f'L{level}S{sector}', level, sector, workers, cache
        ) as client:
            client.request('setup', command='ivp-state 1', observe=False)
            for row in rows:
                serial, parent = int(row['serial']), row['parent']
                if parent:
                    handle, owner = parents[int(parent)]
                    target = (owner + 1 + serial % (workers - 1)) % workers
                    start = perf_counter_ns()
                    reply = client.request(
                        'advance', node=handle, worker=target, commands=json.loads(row['commands'])
                    )
                    elapsed = perf_counter_ns() - start
                    if reply['worker'] != target:
                        raise ValueError(f'L{level} S{sector} node {serial}: wrong worker')
                    samples.append(
                        dict(
                            serial=serial,
                            worker=target,
                            bytes=reply['bytes'],
                            restore_ns=reply['restore_ns'],
                            roundtrip_ns=elapsed,
                        )
                    )
                else:
                    target = 0
                    reply = client.request('root')
                if observation_digest(reply['state']) != row['state_sha256']:
                    raise ValueError(f'L{level} S{sector} node {serial}: migrated world diverged')
                parents[serial] = reply['node'], target
            stats = client.request('stats')
            for handle, _ in parents.values():
                client.request('release', node=handle)
        sectors.append(
            dict(
                level=level, sector=sector, children=samples, stats=stats, peak_rss=client.peak_rss
            )
        )
    check_inventory_counts(
        {(s['level'], s['sector']): len(s['children']) for s in sectors}, expected
    )
    sizes = distribution([node['bytes'] for s in sectors for node in s['children']], 200_000)
    if not all(any(s['stats'][k] for s in sectors) for k in ('replayed_edges', 'evictions')):
        raise ValueError(f'{workers} workers: the inventory did not exercise replay and eviction')
    return dict(workers=workers, cache_capacity=cache, bytes=sizes, sectors=sectors)
