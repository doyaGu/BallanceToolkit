#!/usr/bin/env python3
"""Play a Ballance level through with no plan, finding the way by trying it
in the game (ballance/autoplay/level.py).

    ballance_explore_level.py LEVEL --game DIR --work DIR [--sectors 1,3]

LEVEL is an original level's number (1..13), any `.nmo` level or a level
project folder.  Each sector is searched and played headless in
the harness, its links tried as needed; what was tried is kept in
WORK/trials.json and reused by later runs.  Each run of the game gets a
folder under WORK.  The sectors passed and failed are printed at the end.
"""

from __future__ import annotations

import argparse
import sys
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from ballance.autoplay.level import LevelExplorer  # noqa: E402
from ballance.core.nmo import Nmo, add_nmo_argument  # noqa: E402
from ballance.runtime.run_input import level_source  # noqa: E402
from ballance.core.config import add_game_argument  # noqa: E402


def main() -> int:
    parser = argparse.ArgumentParser(description='Play a level through by trying it.')
    parser.add_argument(
        'level', type=level_source,
        help='An original level number (1..13), a .nmo file or a level project folder',
    )
    add_game_argument(parser)
    parser.add_argument('--work', type=Path, required=True, help='Where runs and trials go')
    parser.add_argument('--sectors', help='Only these sectors, e.g. 1,3')
    parser.add_argument('--workers', type=int, default=12, help='Links tried at once')
    add_nmo_argument(parser)
    args = parser.parse_args()
    started = time.time()
    explorer = LevelExplorer(
        Nmo(args.nmo), args.game, args.level, args.work,
        log=lambda line: print(line, flush=True), workers=args.workers,
    )
    sectors = [int(s) for s in args.sectors.split(',')] if args.sectors else None
    results = explorer.play(sectors)
    passed = [r.sector for r in results if r.passed]
    print(
        f'level {args.level}: passed {len(passed)} of {len(results)} sectors {passed}, '
        f'{time.time() - started:.0f} s'
    )
    return 0 if len(passed) == len(results) else 1


if __name__ == '__main__':
    sys.exit(main())
