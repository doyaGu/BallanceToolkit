#!/usr/bin/env python3
"""Exercise a single native worker through the public JSONL control protocol."""

import argparse
import gzip
import hashlib
import json
import os
from pathlib import Path
import platform
import sys
from tempfile import TemporaryDirectory
from time import perf_counter_ns

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from ballance.core.nmo import Nmo, add_nmo_argument
from ballance.verify.checkpoint import FIXTURES, observation_digest, read_node_inventory
from ballance.verify.checkpoint_benchmark import (
    check_inventory_counts,
    distribution,
    restore_orders,
)
from ballance.verify.checkpoint_pool import sector_worker


def first_root_rollback(nmo, game, folder, level, sector, inventory_root):
    command = 'step 1 1'
    with sector_worker(nmo, game, folder / 'reference', level, sector) as reference:
        root_state = reference.request('setup', command='ivp-state 1')['state']
        next_state = reference.request('setup', command=command)['state']
    if root_state != inventory_root or next_state['frame'] != root_state['frame'] + 1:
        raise ValueError(f'L{level} S{sector}: independent root or one-frame reference diverged')

    # This worker has never captured a relative node or probed a search edge.
    with sector_worker(nmo, game, folder / 'root-rollback', level, sector) as worker:
        worker.request('setup', command='ivp-state 1', observe=False)
        root = worker.request('root')
        node = root['node']
        if root['state'] != root_state:
            raise ValueError(f'L{level} S{sector}: cold worker root diverged')
        probe = worker.request('probe', node=node, commands=[command])
        restored = worker.request('restore', node=node)['state']
        resumed = worker.request('advance', node=node, commands=[command])['state']
        if (
            'node' in probe or probe['state'] != next_state
            or restored != root_state or resumed != next_state
        ):
            raise ValueError(f'L{level} S{sector}: first root rollback or continuation diverged')
    return probe['rollback_ns']


def inventory(nmo, game, folder, level, sector, rows, rounds):
    children = []
    with sector_worker(nmo, game, folder, level, sector) as worker:
        worker.request('setup', command='ivp-state 1', observe=False)
        handles = {}
        for row in rows:
            if row['parent']:
                parent = handles[row['parent']]
                commands = json.loads(row['commands'])
                # Probe before publishing the child. Capture learns which pages the edge touched.
                replay = worker.request('probe', node=parent, commands=commands)
            start = perf_counter_ns()
            if row['parent']:
                result = worker.request('advance', node=parent, commands=commands)
            else:
                result = worker.request('root')
                inventory_root = result['state']
                root_metrics = {
                    key: result[key]
                    for key in ('bytes', 'capture_ns', 'workspace', 'geometry_bytes', 'wave_bytes')
                }
            elapsed = perf_counter_ns() - start
            state = result.pop('state')
            if (
                observation_digest(state) != row['state_sha256']
                or state['frame'] != int(row['frame'])
                or len(state['ivp']) != int(row['bodies'])
            ):
                raise ValueError(
                    f'L{level} S{sector} node {row["serial"]} diverged at frame {state["frame"]}'
                )
            handles[row['serial']] = result['node']
            if row['parent']:
                trial = worker.request('probe', node=result['node'], commands=['step 1 1'])
                if trial['state']['frame'] != state['frame'] + 1 or 'node' in trial:
                    raise ValueError('one-frame probe failed')
                if replay['state'] != state:
                    raise ValueError(
                        f'L{level} S{sector} node {row["serial"]}: probe and advance diverged'
                    )
                children.append(
                    dict(
                        serial=int(row['serial']),
                        parent=int(row['parent']),
                        handle=result['node'],
                        bytes=result['bytes'],
                        workspace=result['workspace'],
                        capture_ns=result['capture_ns'],
                        roundtrip_ns=elapsed,
                        unsaved_ns=trial['rollback_ns'],
                        edge_rollback_ns=replay['rollback_ns'],
                        restore_ns=[],
                    )
                )
        worker.request('restore', node=handles[rows[0]['serial']], observe=False)
        by_serial = {child['serial']: child for child in children}
        for order in restore_orders(by_serial, rounds, level, sector):
            for serial in order:
                child = by_serial[serial]
                reply = worker.request('restore', node=child['handle'], observe=False)
                child['restore_ns'].append(reply['restore_ns'])
        for row in rows:
            handle = handles[row['serial']]
            state = worker.request('restore', node=handle)['state']
            if observation_digest(state) != row['state_sha256']:
                raise ValueError(f'L{level} S{sector} node {row["serial"]} restore diverged')
            worker.request('release', node=handle)
    root_metrics['unsaved_restore_ns'] = first_root_rollback(
        nmo, game, folder, level, sector, inventory_root
    )
    return dict(
        level=level, sector=sector, root=root_metrics, children=children, peak_rss=worker.peak_rss
    )


def memory(nmo, game, folder, level, count):
    with sector_worker(nmo, game, folder, level, 1) as worker:
        root = worker.request('root')
        states = []
        parent = root['node']
        # Different frame numbers guarantee distinct initial states, including
        # when the controlled ball is stationary. Keep all their handles live.
        for i in range(count):
            child = worker.request('advance', node=parent, commands=[f'step 1 {i % 16}'])
            parent = child['node']
            states.append((parent, child['state']['frame'], child['bytes']))
        if len({frame for _, frame, _ in states}) != count:
            raise ValueError('memory workload failed to create distinct frames')
        worker.request('release', node=root['node'])
        retained = sum(size for _, _, size in states)
        advanced = 0
        max_workspace = root['workspace']
        peak_nodes = retained
        for i, (node, frame, old_bytes) in enumerate(states):
            target = frame + 300
            while frame < target:
                child = worker.request(
                    'advance', node=node, commands=[f'step {target - frame} {i % 16}']
                )
                new_frame = child['state']['frame']
                if not frame < new_frame <= target:
                    raise ValueError('advance failed to reach the requested frame')
                advanced += new_frame - frame
                peak_nodes = max(peak_nodes, retained + child['bytes'])
                max_workspace = max(max_workspace, child['workspace'])
                retained += child['bytes'] - old_bytes
                worker.request('release', node=node)
                frame, node, old_bytes = new_frame, child['node'], child['bytes']
            states[i] = (node, frame, old_bytes)
        for node, _, _ in states:
            worker.request('release', node=node)
    return dict(
        level=level,
        states=count,
        frames=advanced,
        root_bytes=root['bytes'],
        root_geometry_bytes=root['geometry_bytes'],
        root_wave_bytes=root['wave_bytes'],
        max_workspace=max_workspace,
        peak_node_bytes=peak_nodes,
        peak_rss=worker.peak_rss,
    )


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    add_nmo_argument(parser)
    parser.add_argument('--game', required=True, type=Path)
    parser.add_argument('--output', required=True, type=Path)
    parser.add_argument('--suite', choices=['inventory', 'memory', 'all'], default='all')
    parser.add_argument(
        '--require-budget',
        action='store_true',
        help='fail after writing all results on a budget miss',
    )
    parser.add_argument('--rounds', type=int, default=30)
    args = parser.parse_args()
    if args.rounds < 1:
        parser.error('--rounds must be positive')
    groups, expected = read_node_inventory()
    nmo, game = Nmo(args.nmo), args.game.resolve()
    report = dict(
        platform=platform.platform(),
        rounds=args.rounds,
        memory_metric=(
            'PeakWorkingSetSize before close'
            if sys.platform == 'win32'
            else 'wait4 peak RSS through exit'
        ),
        sample_order='probe-before-advance; root then distinct shuffled children',
        executable_sha256=hashlib.sha256(Path(nmo.executable).read_bytes()).hexdigest(),
        inventory_sha256=hashlib.sha256((FIXTURES / 'nodes.csv').read_bytes()).hexdigest(),
    )
    with TemporaryDirectory() as temp:
        if args.suite != 'memory':
            sectors = report['sectors'] = []
            for (level, sector), rows in groups.items():
                sectors.append(
                    inventory(
                        nmo,
                        game,
                        Path(temp) / f'L{level}S{sector}',
                        level,
                        sector,
                        rows,
                        args.rounds,
                    )
                )
                print(
                    f'L{level} S{sector}: {len(rows) - 1} children verified',
                    file=sys.stderr,
                    flush=True,
                )
            nodes = [node for sector in sectors for node in sector['children']]
            check_inventory_counts(
                {(s['level'], s['sector']): len(s['children']) for s in sectors}, expected
            )
            ns = sum(node['roundtrip_ns'] for node in nodes)
            report['summary'] = dict(
                bytes=distribution([n['bytes'] for n in nodes], 200000),
                restore_ns=distribution([t for n in nodes for t in n['restore_ns']], 200000),
                root_unsaved_restore_ns=distribution(
                    [s['root']['unsaved_restore_ns'] for s in sectors], 200000
                ),
                unsaved_ns=distribution([n['unsaved_ns'] for n in nodes], 200000),
                edge_rollback_ns=distribution([n['edge_rollback_ns'] for n in nodes], 200000),
                advance_roundtrip_ns=distribution([n['roundtrip_ns'] for n in nodes]),
                children_per_second=len(nodes) * 1e9 / ns,
            )
        if args.suite != 'inventory':
            if sys.platform != 'win32' and not hasattr(os, 'wait4'):
                parser.error('this platform has no peak process memory collector')
            measurements = report['memory'] = []
            for level in (1, 6, 12):
                for count in (16, 100, 320):
                    result = memory(nmo, game, Path(temp) / f'mem{level}-{count}', level, count)
                    measurements.append(result)
                    print(result, file=sys.stderr, flush=True)
    opener = gzip.open if args.output.suffix == '.gz' else open
    with opener(args.output, 'wt') as output:
        json.dump(report, output, separators=(',', ':'))
        output.write('\n')
    print(json.dumps(report.get('summary', report.get('memory')), indent=2))
    if args.require_budget:
        summary = report.get('summary', {})
        if any(
            summary.get(k, {}).get('over', 0)
            for k in (
                'bytes', 'restore_ns', 'root_unsaved_restore_ns', 'unsaved_ns', 'edge_rollback_ns'
            )
        ) or any(
            m['peak_rss'] >= 400000000 for m in report.get('memory', []) if m['states'] == 320
        ):
            raise SystemExit(1)


if __name__ == '__main__':
    main()
