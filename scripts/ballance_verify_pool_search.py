#!/usr/bin/env python3
"""Compare the native sector search at 1, 4 and 8 workers and verify job lifetimes."""

import argparse
import hashlib
import json
import platform
import sys
import tempfile
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from ballance.core.nmo import Nmo, add_nmo_argument
from ballance.verify.checkpoint_pool import migrate_inventory
from ballance.verify.pool_search import (
    compare_searches,
    completion_reversal,
    lifecycle,
    replay,
    search,
)


def verify(args, work, report):
    nmo, game = Nmo(args.nmo), args.game.resolve()
    executable = Path(nmo.executable)
    level = game / '3D Entities' / 'Level' / f'Level_{args.level:02d}.NMO'
    digest = hashlib.sha256(executable.read_bytes()).hexdigest()
    report['inputs'].update(
        executable=str(executable),
        executable_sha256=digest,
        platform=platform.platform(),
        level_sha256=hashlib.sha256(level.read_bytes()).hexdigest(),
    )
    widths = list(args.workers)
    for width in widths:
        run = search(
            nmo,
            game,
            work / f'search-{width}',
            args.level,
            args.sector,
            args.seed,
            args.tries,
            width,
            args.cache,
            turn=args.turn,
        )
        report['workers'][width] = run
        outcome = run['outcome']
        compare_searches(report['workers'][widths[0]]['outcome'], outcome)
        run['replay'] = replay(
            nmo,
            game,
            work / f'replay-{width}',
            args.level,
            args.sector,
            outcome,
        )
        count = sum(len(r['candidates']) for r in outcome['rounds'])
        print(
            f'{width} workers: {len(outcome["rounds"])} rounds, {count} candidates, '
            f'{len(outcome["edges"])} edges, replay through frame {run["replay"]["frame"]}',
            flush=True,
        )
        if width > 1:
            for previous in [w for w in widths if w < width]:
                report['completion_reversals'][f'{previous}-{width}'] = completion_reversal(
                    report['workers'][previous]['completion_barriers'],
                    run['completion_barriers'],
                )
            for cycle in range(args.lifecycle_cycles):
                report['lifecycles'].append(
                    dict(
                        workers=width,
                        cycle=cycle + 1,
                        **lifecycle(
                            nmo,
                            game,
                            work / f'life-{width}-{cycle}',
                            args.level,
                            args.sector,
                            width,
                            args.cache,
                        ),
                    )
                )
    if args.inventory:
        report['inventory'] = []
        for width in [w for w in widths if w > 1]:
            inventory = migrate_inventory(nmo, game, work / f'inventory-{width}', width, args.cache)
            report['inventory'].append(inventory)
            if inventory['bytes']['over']:
                raise ValueError(f'{width} workers: published node exceeds 200,000 bytes')
    if hashlib.sha256(executable.read_bytes()).hexdigest() != digest:
        raise ValueError('CLI executable changed during the search comparison')
    report['passed'] = True


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    add_nmo_argument(parser)
    parser.add_argument('--game', type=Path, required=True)
    parser.add_argument('--output', type=Path, required=True, help='full search and job trace JSON')
    parser.add_argument(
        '--inventory', action='store_true', help='also migrate every fixed Level 1/6 edge'
    )
    parser.add_argument('--level', type=int, default=1)
    parser.add_argument('--sector', type=int, default=1)
    parser.add_argument('--seed', type=int, default=1)
    parser.add_argument('--tries', type=int, default=3000)
    parser.add_argument('--cache', type=int, default=2, help='child slots per parallel worker')
    parser.add_argument(
        '--workers',
        type=int,
        nargs='+',
        default=[1, 4, 8],
        help='worker widths to compare (1..32; default 1 4 8)',
    )
    parser.add_argument('--turn', type=int, help='fixed states expanded per round across all widths')
    parser.add_argument('--lifecycle-cycles', type=int, default=2)
    args = parser.parse_args()
    if min(args.level, args.sector, args.seed, args.tries, args.cache) < 1:
        parser.error('level, sector, seed, tries and cache must be positive')
    if args.turn is not None and args.turn < 1:
        parser.error('--turn must be positive')
    if not args.workers or any(not (1 <= w <= 32) for w in args.workers):
        parser.error('--workers entries must be between 1 and 32')
    if args.lifecycle_cycles < 2:
        parser.error('lifecycle verification requires at least two new sessions per width')
    report = dict(
        inputs=dict(
            level=args.level,
            sector=args.sector,
            search_seed=args.seed,
            simulation_seed=1,
            tries=args.tries,
            parallel_cache=args.cache,
            workers=list(args.workers),
            lifecycle_cycles=args.lifecycle_cycles,
        ),
        workers={},
        completion_reversals={},
        lifecycles=[],
        passed=False,
    )
    try:
        with tempfile.TemporaryDirectory() as folder:
            verify(args, Path(folder), report)
    except (RuntimeError, OSError, ValueError) as exc:
        report['error'] = str(exc)
        print(exc, file=sys.stderr)
    finally:
        args.output.parent.mkdir(parents=True, exist_ok=True)
        args.output.write_text(json.dumps(report, separators=(',', ':')) + '\n', encoding='utf-8')
    return 0 if report['passed'] else 1


if __name__ == '__main__':
    sys.exit(main())
