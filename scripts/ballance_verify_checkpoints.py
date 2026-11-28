#!/usr/bin/env python3
"""Replay the checkpoint baseline against nmo behavior run with native IVP."""

import argparse
import json
import os
import sys
import tempfile
from pathlib import Path
from zipfile import ZipFile

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from ballance.core.nmo import Nmo, add_nmo_argument
from ballance.verify.checkpoint import (
    FIXTURES,
    check_artifact,
    compare_probes,
    replay,
    replay_nodes,
    replay_probes,
    repeat_node,
)


def parse_args():
    parser = argparse.ArgumentParser(description=__doc__)
    add_nmo_argument(parser)
    parser.add_argument('--game', type=Path, required=True)
    parser.add_argument('--evidence', type=Path, help='pre-M1-evidence.zip for full routes')
    parser.add_argument('--region', action='store_true', help='use native engine and IVP regions')
    parser.add_argument('--route', action='append', help='e.g. level-6 or level-6-s2')
    parser.add_argument('--fork-at', type=int, help='compare the same suffix in a POSIX fork')
    parser.add_argument('--perturb-frame', type=int, help='toggle Right to test divergence reports')
    parser.add_argument(
        '--nodes',
        choices=('fork', 'replay', 'probe'),
        help='check node replays, or compare checkpoint and fork probes at every node',
    )
    parser.add_argument(
        '--probe-replay',
        action='store_true',
        help='compare checkpoint probes with independent ordinary runs on this platform',
    )
    parser.add_argument(
        '--probe-reference',
        type=Path,
        metavar='NMO',
        help='compare Level 1/6 probe replies with a POSIX reference CLI and check parent logs',
    )
    parser.add_argument(
        '--repeat-node',
        nargs=3,
        type=int,
        metavar=('LEVEL', 'SECTOR', 'NODE'),
        help='repeat one command history and its captured per-frame keys in fresh worlds',
    )
    parser.add_argument(
        '--runs', type=int, help='independent trials per input mode with --repeat-node (default 5)'
    )
    args = parser.parse_args()
    if args.runs is not None and (not args.repeat_node or args.runs < 1):
        parser.error('--runs needs --repeat-node and a positive count')
    if args.repeat_node:
        if any(
            (
                args.route,
                args.evidence,
                args.nodes,
                args.probe_replay,
                args.probe_reference,
                args.perturb_frame is not None,
                args.fork_at is not None,
            )
        ):
            parser.error('--repeat-node is a standalone diagnostic')
    if (args.fork_at is not None or args.nodes in ('fork', 'probe')) and not hasattr(os, 'mkfifo'):
        parser.error('the legacy fork comparison requires POSIX')
    if args.nodes == 'probe' and not args.region:
        parser.error('--nodes probe needs --region')
    if args.probe_reference and not args.region:
        parser.error('--probe-reference needs --region for the checkpoint side')
    return args


def replay_routes(args, manifest):
    routes = args.route or (['level-1', 'level-6'] if args.evidence else ['level-1'])
    # A platform-local replay can run on a host with a different reference trajectory.
    if args.probe_replay and not (
        args.route or args.evidence or args.fork_at is not None or args.perturb_frame is not None
    ):
        routes = []
    allowed = manifest['routes'] if args.evidence else ['level-1']
    if any(route not in allowed for route in routes):
        raise ValueError(f'available routes: {", ".join(allowed)}')
    return routes


def run(args, work):
    nmo, game = Nmo(args.nmo), args.game.resolve()
    reference = Nmo(str(args.probe_reference.resolve())) if args.probe_reference else None
    if args.repeat_node:
        result = repeat_node(nmo, game, work, *args.repeat_node, args.runs or 5, region=args.region)
        print(json.dumps(result), flush=True)
        fixed = result['fixed_input']
        return bool(
            fixed
            and fixed['matching_nodes'] == fixed['matching_traces'] == result['runs']
            and len(result['input_tapes']) == 1
        )
    manifest = json.loads((FIXTURES / 'manifest.json').read_text())
    path = args.evidence or FIXTURES / 'short.zip'
    check_artifact(
        path, manifest['sha256']['pre-M1-evidence.zip' if args.evidence else 'short.zip']
    )
    with ZipFile(path) as archive:
        for route in replay_routes(args, manifest):
            result = replay(
                nmo,
                game,
                work / route,
                archive,
                route,
                args.fork_at,
                args.perturb_frame,
                region=args.region,
            )
            print(json.dumps(result), flush=True)
    if args.nodes:
        result = replay_nodes(
            nmo, game, work / 'nodes', args.nodes, region=args.region, reference=reference
        )
        print(json.dumps(result), flush=True)
    if args.probe_replay:
        print(json.dumps(replay_probes(nmo, game, work / 'probe-replay')), flush=True)
    if reference:
        print(
            json.dumps(compare_probes(nmo, reference, game, work / 'probes', region=args.region)),
            flush=True,
        )
    return True


def main():
    args = parse_args()
    try:
        with tempfile.TemporaryDirectory() as temp:
            return 0 if run(args, Path(temp)) else 1
    except (OSError, RuntimeError, ValueError) as error:
        print(error, file=sys.stderr)
        return 1


if __name__ == '__main__':
    sys.exit(main())
