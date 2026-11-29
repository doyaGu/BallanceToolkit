#!/usr/bin/env python3
"""Play an original level through by seeking its way in the game itself.

    ballance_seek_level.py 1 --game ~/Ballance --work /tmp/seek1 --nmo build/cli/nmo

Each sector's way is sought from the state the last ended in (autoplay.seek).
The commands found are written to WORK/route.ctl and played once more in a
new game, to check they come to the same end.  A whole route already in WORK
that arrives no later is kept instead; --refine N goes over the route N
times frame by frame (autoplay.refine), --route does so to the one in WORK.
To watch them, give the file to `nmo behavior run --control --window --delta
16.666666` on its stdin (the command is printed).
"""

from __future__ import annotations

import argparse
import json
import os
import sys
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from ballance.autoplay.level import START_BALLS  # noqa: E402
from ballance.autoplay.refine import Refiner  # noqa: E402
from ballance.autoplay.sim import Sim  # noqa: E402
from ballance.autoplay.solve import Solver, replay_route  # noqa: E402
from ballance.core.nmo import Nmo, add_nmo_argument  # noqa: E402
from ballance.verify import harness  # noqa: E402
from ballance.verify.play import BALLS  # noqa: E402


def main() -> int:
    parser = argparse.ArgumentParser(description='Seek a level through in the game.')
    parser.add_argument('level', type=int)
    parser.add_argument('--game', type=Path, required=True, help='The Ballance folder')
    parser.add_argument('--work', type=Path, required=True, help='Where the game writes')
    parser.add_argument('--tries', type=int, default=20000, help='Most tries per sector search')
    parser.add_argument('--first', type=int, default=1, help='The sector to start at')
    parser.add_argument('--last', type=int, help='The sector to end with')
    parser.add_argument('--book', type=Path, help='What tries taught, kept across levels')
    parser.add_argument('--on', action='store_true', help='Past a sector with no way, try the next')
    parser.add_argument('--quick', action='store_true', help='Keep each way as first found')
    parser.add_argument('--again', type=int, default=1, help='Times each sector is sought')
    parser.add_argument(
        '--seeds', type=int, default=1,
        help='Searches of a sector gone on with in turn, the first to arrive kept',
    )
    parser.add_argument('--refine', type=int, default=0, help='Times the way is refined by frames')
    parser.add_argument('--beam', type=int, default=2, help='Beam width for frame-by-frame refiner')
    parser.add_argument('--route', action='store_true', help='Refine the route WORK already has')
    parser.add_argument('--backend', choices=('fork', 'pool'), default='fork',
                        help='Simulation backend for search and refinement')
    parser.add_argument('--workers', type=int, default=1,
                        help='Native pool worker count, 1..32 (default 1)')
    parser.add_argument('--turn', type=int,
                        help='States expanded per search round (default: 4 for <=8 workers, workers//2 for >8)')
    parser.add_argument('--at-once', type=int,
                        help='Parallel batch width for shorten() (default: 48 for <=8 workers, workers*4 for >8)')
    add_nmo_argument(parser)
    args = parser.parse_args()
    if not (1 <= args.workers <= 32):
        parser.error('--workers must be between 1 and 32')
    if args.turn is not None and args.turn < 1:
        parser.error('--turn must be positive')
    if args.at_once is not None and args.at_once < 1:
        parser.error('--at-once must be positive')
    if args.workers != 1 and args.backend != 'pool':
        parser.error('--workers > 1 requires --backend pool')
    if args.backend == 'fork' and os.name != 'posix':
        parser.error('--backend fork requires POSIX; use --backend pool on this platform')
    nmo = Nmo(args.nmo)
    began = time.time()
    route, best = args.work / 'route.ctl', args.work / 'best.json'

    def arrived(frame: int) -> None:
        """Notes the frame the route in WORK arrives at: one to beat."""
        best.write_text(json.dumps({'level': args.level, 'frame': frame}), encoding='utf-8')

    ball = START_BALLS.get(args.level, 'Wood')

    def start(trace=None):
        # The refiner records its input trajectory in one continuous world.
        # Branching candidates must keep file effects private.
        return Sim.start(
            nmo, args.game, args.level, args.work / 'refine', args.first, ball, trace=trace,
            backend='fork' if trace else args.backend, workers=1 if trace else args.workers,
        )

    if args.route:
        probe = Sim.start(nmo, args.game, args.level, args.work / 'refine', args.first, ball)
        try:
            opening = list(probe.opening)
        finally:
            probe.close()
        commands = [c for c in route.read_text(encoding='utf-8').split('\n') if c]
        commands = commands[len(opening):-1]  # without the opening and the wait at the end
    else:
        solver = Solver(
            nmo, args.game, args.level, args.work, book=args.book,
            backend=args.backend, workers=args.workers,
            turn=args.turn, at_once=args.at_once,
        )
        solution = solver.solve(
            tries=args.tries, first=args.first, last=args.last, on=args.on,
            shorten=not args.quick, sure=not args.quick, race=not args.quick,
            again_times=args.again, seeds=args.seeds,
        )
        opening, commands = solution.opening, solution.commands()[len(solution.opening):]
        passed = [leg.sector for leg in solution.legs]
        print(
            f'level {args.level}: sectors {passed} of {len(solver.goals)}, '
            f'{"finished" if solution.finished else "not finished"} at frame {solution.frame}, '
            f'{time.time() - began:.0f} s'
        )
        if not solution.legs or solution.missed:
            return 1
        state = solver.replay(solution, args.first)
        ok = solution.matches_replay(state)
        print(
            f'played again: frame {state.frame}, {state.deaths} deaths, '
            f'{"the same" if ok else "NOT the same"}'
        )
        if not ok or not (solution.finished or args.last):
            return 1
        # the route WORK has is kept if it is a whole one that arrives no later
        kept = json.loads(best.read_text(encoding='utf-8')) if best.is_file() else {}
        whole = solution.finished and args.first == 1
        if whole and kept.get('level') == args.level and kept.get('frame', 1 << 30) <= state.frame:
            print(f'kept the route already here: it arrives at frame {kept["frame"]}')
            commands = [c for c in route.read_text(encoding='utf-8').split('\n') if c]
            commands = commands[len(opening):-1]
        else:
            route.write_text(
                '\n'.join(opening + commands + ['step 300 0']) + '\n', encoding='utf-8'
            )
            if whole:
                arrived(state.frame)
    guide_commands = list(commands)
    for n in range(args.refine):
        began = time.time()
        hold = 8 if n == 0 else 4
        refined, frame = Refiner(
            start, commands, args.work, hold=hold, beam=args.beam,
            guide_commands=guide_commands if n > 0 else None,
        ).run()
        if frame is None:
            if args.last is not None:
                break
            print('refinement input did not reach the finish', file=sys.stderr)
            return 1
        replay = replay_route(
            nmo, args.game, args.level, args.work / 'refined-replay', args.first, refined
        )
        if not replay.finished or replay.frame != frame or replay.deaths:
            print(
                f'refined route failed independent replay at frame {replay.frame}',
                file=sys.stderr,
            )
            return 1
        if refined == commands:
            break
        commands = refined
        route.write_text('\n'.join(opening + commands + ['step 300 0']) + '\n', encoding='utf-8')
        if args.first == 1:
            arrived(frame)
        print(f'refined {n + 1} (hold={hold}, beam={args.beam}): arrives at frame {frame}, {time.time() - began:.0f} s')
    base = harness.ensure(nmo, args.first)
    print(
        f'watch: cd {args.game} && NMO_DATA_DIR={harness.DATA_DIR} {nmo.executable} behavior run '
        f'--control --window --delta 16.666666 --physics ivp --write {args.work} '
        f'--path {args.game} --observe Ball_Wood --steer-object {BALLS} {base} '
        f'< {route} > /dev/null'
    )
    return 0


if __name__ == '__main__':
    sys.exit(main())
