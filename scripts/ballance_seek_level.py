#!/usr/bin/env python3
"""Play an original level through by seeking its way in the game itself.

    ballance_seek_level.py 1 --game ~/Ballance --work /tmp/seek1 --nmo build/cli/nmo

Each sector's way is sought from the state the last ended in (autoplay.seek).
The commands found are written to WORK/route.ctl and played once more in a
new game, to check they come to the same end.  To watch them, give the file
to `nmo behavior run --control --window --delta 16.666666` on its stdin (the
command is printed).
"""

from __future__ import annotations

import argparse
import sys
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from ballance.autoplay.solve import Solver  # noqa: E402
from ballance.core.nmo import Nmo, add_nmo_argument  # noqa: E402
from ballance.verify import harness  # noqa: E402
from ballance.verify.play import BALLS  # noqa: E402


def main() -> int:
    parser = argparse.ArgumentParser(description='Seek a level through in the game.')
    parser.add_argument('level', type=int)
    parser.add_argument('--game', type=Path, required=True, help='The Ballance folder')
    parser.add_argument('--work', type=Path, required=True, help='Where the game writes')
    parser.add_argument('--tries', type=int, default=20000, help='Most tries a sector')
    parser.add_argument('--first', type=int, default=1, help='The sector to start at')
    parser.add_argument('--last', type=int, help='The sector to end with')
    parser.add_argument('--book', type=Path, help='What tries taught, kept across levels')
    parser.add_argument('--on', action='store_true', help='Past a sector with no way, try the next')
    parser.add_argument('--quick', action='store_true', help='Keep each way as first found')
    parser.add_argument('--again', type=int, default=1, help='Times each sector is sought')
    add_nmo_argument(parser)
    args = parser.parse_args()
    nmo = Nmo(args.nmo)
    began = time.time()
    solver = Solver(nmo, args.game, args.level, args.work, book=args.book)
    solution = solver.solve(
        args.tries, args.first, args.last, args.on, not args.quick, not args.quick,
        not args.quick, args.again,
    )
    route = args.work / 'route.ctl'
    route.write_text('\n'.join(solution.commands() + ['step 300 0']) + '\n', encoding='utf-8')
    passed = [leg.sector for leg in solution.legs]
    print(
        f'level {args.level}: sectors {passed} of {len(solver.goals)}, '
        f'{"finished" if solution.finished else "not finished"} at frame {solution.frame}, '
        f'{time.time() - began:.0f} s'
    )
    if not solution.legs or solution.missed:
        return 1
    state = solver.replay(solution, args.first)
    same = state.frame == solution.frame and state.finished == solution.finished
    print(f'played again: frame {state.frame}, {"the same" if same else "NOT the same"}')
    base = harness.ensure(nmo, args.first)
    print(
        f'watch: cd {args.game} && NMO_DATA_DIR={harness.DATA_DIR} {nmo.executable} behavior run '
        f'--control --window --delta 16.666666 --physics ivp --write {args.work} '
        f'--path {args.game} --observe Ball_Wood --steer-object {BALLS} {base} '
        f'< {route} > /dev/null'
    )
    return 0 if same and (solution.finished or args.last) else 1


if __name__ == '__main__':
    sys.exit(main())
