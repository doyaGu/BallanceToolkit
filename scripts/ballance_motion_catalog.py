#!/usr/bin/env python3
"""Refresh measured native motion bounds from a local Ballance installation."""

import argparse
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from ballance.core.nmo import Nmo, add_nmo_argument
from ballance.core.project import write_json
from ballance.extract.motion import measure
from ballance.core.config import add_game_argument  # noqa: E402

if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    add_game_argument(parser)
    parser.add_argument('-o', '--out', type=Path, required=True)
    add_nmo_argument(parser)
    args = parser.parse_args()
    write_json(args.out, measure(args.game, Nmo(args.nmo)))
    print(args.out)
