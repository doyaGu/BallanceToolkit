#!/usr/bin/env python3
"""Compare whole-level search, optional refinement and independent replay on one POSIX host.

Exit success requires matching routes and observations. Compare the reported wall times on an
otherwise idle machine to assess throughput.
"""

import argparse
import hashlib
import json
import os
from pathlib import Path
import shutil
import subprocess
import sys
from time import perf_counter

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from ballance.autoplay.level import START_BALLS
from ballance.autoplay.sim import Sim
from ballance.core.nmo import Nmo, add_nmo_argument
from ballance.verify.checkpoint import observation_digest
from ballance.verify import harness


def digest(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def independent_replay(nmo, game, level, work, route):
    commands = route.read_text(encoding='utf-8').splitlines()
    if not commands or commands.pop() != 'step 300 0':
        raise ValueError('expected the seek route to end with the viewing delay')
    sim = Sim.open(nmo, game, level, work, ball=START_BALLS.get(level, 'Wood'))
    checkpoints = []
    observations = []
    try:
        sim.run('ivp-state 1')
        for command in commands:
            before = sim.state.checkpoints
            sim.send(command)
            snapshot = sim.receive_snapshot()
            observations.append(observation_digest(snapshot))
            if sim.state.checkpoints != before:
                checkpoints.append([sim.state.checkpoints, sim.state.frame])
        return dict(
            finished=sim.state.finished,
            deaths=sim.state.deaths,
            checkpoints=sim.state.checkpoints,
            checkpoint_frames=checkpoints,
            frame=sim.state.frame,
            observations=observations,
        )
    finally:
        sim.close()


def run(args, nmo, level, backend, folder, source=None):
    folder.mkdir(parents=True)
    work = folder / ('refine' if source else 'solve')
    cmd = [
        sys.executable,
        '-u',
        str(Path(__file__).with_name('ballance_seek_level.py')),
        str(level),
        '--game',
        str(args.game),
        '--nmo',
        nmo.executable,
        '--work',
        str(work),
        '--backend',
        backend,
        '--seeds',
        '1',
        '--tries',
        str(args.tries),
    ]
    if backend == 'pool':
        cmd.extend(['--workers', str(args.workers)])
    if source:
        work.mkdir()
        for filename in ('route.ctl', 'best.json'):
            shutil.copyfile(source / filename, work / filename)
        cmd.extend(['--route', '--refine', '1', '--beam', str(args.beam)])
    elif args.quick:
        cmd.append('--quick')
    start = perf_counter()
    with (folder / f'{work.name}.log').open('x') as log:
        result = subprocess.run(
            cmd, env={**os.environ, 'PYTHONHASHSEED': '0'}, stdout=log, stderr=subprocess.STDOUT
        )
    elapsed = perf_counter() - start
    record = dict(
        backend=backend,
        level=level,
        exit_code=result.returncode,
        wall_seconds=elapsed,
        passed=False,
    )
    if source:
        record['input_sha256'] = digest(source / 'route.ctl')
        record['input_frame'] = json.loads((source / 'best.json').read_text())['frame']
    if result.returncode == 0:
        route = work / 'route.ctl'
        start = perf_counter()
        try:
            replay = independent_replay(nmo, args.game, level, folder / 'oracle', route)
            best = json.loads((work / 'best.json').read_text())
        except (OSError, RuntimeError, ValueError, KeyError) as error:
            record['replay_error'] = str(error)
            return record
        record.update(
            route_sha256=digest(route), replay=replay, oracle_seconds=perf_counter() - start
        )
        record['passed'] = (
            replay['finished']
            and replay['deaths'] == 0
            and (best == {'level': level, 'frame': replay['frame']})
            and (source is None or replay['frame'] <= record['input_frame'])
        )
    return record


def compare_pair(args, nmo, level, order, prefix, pair, report, reference, source=None):
    passed = True
    for backend in order:
        result = run(args, nmo, level, backend, args.work / f'{prefix}-{backend}', source)
        pair[backend] = result
        if result['passed']:
            outcome = (result['route_sha256'], result['replay'])
            result['matches_reference'] = outcome == reference.setdefault(level, outcome)
        passed &= result['passed'] and result['matches_reference']
        (args.work / 'report.json').write_text(json.dumps(report, indent=2) + '\n')
        print(
            f'{prefix} {backend}: {result["wall_seconds"]:.2f}s, '
            f'passed={result["passed"]}, matches={result.get("matches_reference")}',
            flush=True,
        )
    return passed


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    add_nmo_argument(parser)
    parser.add_argument('--game', type=Path, required=True)
    parser.add_argument(
        '--work', type=Path, required=True, help='New directory for runs and report'
    )
    parser.add_argument('--levels', type=int, nargs='+', default=[1, 3, 6])
    parser.add_argument('--workers', type=int, default=4, help='Native pool worker count (1..32)')
    parser.add_argument('--tries', type=int, default=20000)
    parser.add_argument('--quick', action='store_true', help='Take the first route to each goal')
    parser.add_argument('--repeat', type=int, default=2)
    parser.add_argument('--pool-first', action='store_true', help='Start paired runs with the pool')
    parser.add_argument(
        '--refine-levels',
        type=int,
        nargs='+',
        default=[],
        help='Also refine these solved levels from the same fork route',
    )
    parser.add_argument('--beam', type=int, default=2, help='Beam width of the refinement pass')
    args = parser.parse_args()
    if not (1 <= args.workers <= 32):
        parser.error('--workers must be between 1 and 32')
    if min(args.repeat, args.tries, args.beam) < 1:
        parser.error('--repeat, --tries and --beam must be positive')
    if not set(args.refine_levels).issubset(args.levels):
        parser.error('--refine-levels must be a subset of --levels')
    if os.name != 'posix':
        parser.error('the reference backend requires POSIX fork')
    args.work.mkdir(parents=True, exist_ok=False)
    nmo = Nmo(args.nmo)
    harness_path = harness.ensure(nmo, 1)
    report = dict(
        executable_sha256=digest(Path(nmo.executable)),
        simulation_seed=1,
        search_seed=1,
        python_hash_seed=0,
        tries=args.tries,
        quick=args.quick,
        workers=args.workers,
        harness_sha256=digest(harness_path),
        level_sha256={},
        rounds=[],
        solve_totals=[],
        refinement_beam=args.beam if args.refine_levels else None,
        passed=False,
    )
    for level in args.levels:
        path = args.game / '3D Entities' / 'Level' / f'Level_{level:02d}.NMO'
        report['level_sha256'][level] = digest(path)
    passed = True
    reference = {}
    refined_reference = {}
    for trial in range(args.repeat):
        pool_first = (trial % 2 == 1) != args.pool_first
        order = ('pool', 'fork') if pool_first else ('fork', 'pool')
        seconds = dict.fromkeys(order, 0.0)
        for level in args.levels:
            entry = dict(level=level, trial=trial + 1, runs={})
            report['rounds'].append(entry)
            prefix = f'{trial + 1}-L{level}'
            solved = compare_pair(args, nmo, level, order, prefix, entry['runs'], report, reference)
            passed &= solved
            for backend in order:
                seconds[backend] += entry['runs'][backend]['wall_seconds']
            if solved and level in args.refine_levels:
                entry['refinement'] = {}
                passed &= compare_pair(
                    args,
                    nmo,
                    level,
                    order,
                    f'{prefix}-refine',
                    entry['refinement'],
                    report,
                    refined_reference,
                    args.work / f'{prefix}-fork' / 'solve',
                )
        report['solve_totals'].append(dict(trial=trial + 1, wall_seconds=seconds))
        print(
            f'Trial {trial + 1} solve totals: fork {seconds["fork"]:.2f}s, '
            f'pool {seconds["pool"]:.2f}s',
            flush=True,
        )
    report['passed'] = passed
    (args.work / 'report.json').write_text(json.dumps(report, indent=2) + '\n')
    return 0 if passed else 1


if __name__ == '__main__':
    sys.exit(main())
