#!/usr/bin/env python3
"""Compare the native sector search at 1, 4 and 8 pool workers and replay its route.

--level is an original level's number (1..13), any `.nmo` level or a level
project folder.
"""

import argparse
import hashlib
import json
import platform
import sys
import tempfile
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from ballance.core.nmo import Nmo, add_nmo_argument
from ballance.runtime.run_input import level_source, resolve_run_input
from ballance.verify.pool_search import (
    compare_searches,
    completion_reversal,
    replay,
    search,
)
from ballance.core.config import add_game_argument  # noqa: E402


def verify(args, work, report):
    nmo, game = Nmo(args.nmo), args.game.resolve()
    executable = Path(nmo.executable)
    run_input = resolve_run_input(args.level, nmo, game, sector=args.sector)
    digest = hashlib.sha256(executable.read_bytes()).hexdigest()
    report['inputs'].update(
        executable=str(executable),
        executable_sha256=digest,
        platform=platform.platform(),
        level_nmo=str(run_input.level_nmo),
        level_sha256=run_input.nmo_sha256,
        ball=run_input.ball,
    )
    widths = list(args.workers)
    for width in widths:
        run = search(
            nmo,
            game,
            work / f'search-{width}',
            run_input,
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
            run_input,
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
    if hashlib.sha256(executable.read_bytes()).hexdigest() != digest:
        raise ValueError('CLI executable changed during the search comparison')
    report['passed'] = True


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    add_nmo_argument(parser)
    add_game_argument(parser)
    parser.add_argument('-o', '--out', '--output', dest='output', type=Path, required=True, help='full search and job trace JSON')
    parser.add_argument(
        '--level', type=level_source, default=1,
        help='An original level number (1..13), a .nmo file or a level project folder',
    )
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
    parser.add_argument(
        '--turn', type=int, help='fixed states expanded per round across all widths'
    )
    args = parser.parse_args()
    if min(args.sector, args.seed, args.tries, args.cache) < 1:
        parser.error('sector, seed, tries and cache must be positive')
    if args.turn is not None and args.turn < 1:
        parser.error('--turn must be positive')
    if not args.workers or any(not (1 <= w <= 32) for w in args.workers):
        parser.error('--workers entries must be between 1 and 32')
    report = dict(
        inputs=dict(
            level=args.level if isinstance(args.level, int) else str(args.level),
            sector=args.sector,
            search_seed=args.seed,
            simulation_seed=1,
            tries=args.tries,
            parallel_cache=args.cache,
            workers=list(args.workers),
        ),
        workers={},
        completion_reversals={},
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
