#!/usr/bin/env python3
"""Pack a built Ballance project directory into a validated, compressed .nmo.

    ballance_pack_level.py PROJECT_DIR -o OUTPUT.nmo [--compress 9] [--strict] [--nmo NMO]

Runs `nmo patch apply --project`, zlib compression with binary validation
(`nmo convert copy --compress N --validate`), and the Ballance level check
gates (`ballance.extract.check`) in one atomic step.
"""

from __future__ import annotations

import argparse
import json
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from ballance.extract import release
from ballance.core.nmo import Nmo, add_nmo_argument


def main() -> int:
    parser = argparse.ArgumentParser(
        description='Pack, compress, validate and check a built Ballance level project.'
    )
    parser.add_argument('folder', type=Path, help='Built project folder containing manifest.json')
    parser.add_argument('-o', '--output', type=Path, required=True, help='Output .nmo file path')
    parser.add_argument(
        '--compress',
        type=int,
        default=9,
        choices=range(10),
        metavar='0-9',
        help='Zlib compression level (0-9, default: 9; 0 writes uncompressed)',
    )
    parser.add_argument(
        '--no-check',
        action='store_true',
        help='Skip ballance_check_level.py compatibility and geometry checks',
    )
    parser.add_argument(
        '--strict',
        action='store_true',
        help='Fail on level-check warnings in addition to errors',
    )
    parser.add_argument('--json', action='store_true', help='Print result as JSON')
    add_nmo_argument(parser)
    args = parser.parse_args()
    try:
        result = release.pack_release(
            args.folder,
            args.output,
            Nmo(args.nmo),
            compress=args.compress,
            check=not args.no_check,
            strict=args.strict,
        )
    except (OSError, RuntimeError, ValueError) as error:
        print(f'error: {error}', file=sys.stderr)
        return 2

    if args.json:
        print(json.dumps(result, indent=2))
    else:
        for item in result['findings']:
            print(f"{item['severity']:7s} {item['code']}: {item['message']}")
        print(
            f"{result['output']} ({result['size_bytes']:,} B, "
            f"{result['errors']} errors, {result['warnings']} warnings, "
            f"{result['notes']} notes)"
        )
    return 0


if __name__ == '__main__':
    sys.exit(main())
