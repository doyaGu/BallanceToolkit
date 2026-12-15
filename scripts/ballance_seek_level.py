#!/usr/bin/env python3
"""Play a level through by seeking its way in the game itself.

    ballance_seek_level.py 1 --game ~/Ballance --work /tmp/seek1 --nmo build/cli/nmo
    ballance_seek_level.py maps/my-level --game ~/Ballance --work /tmp/seek-mine

LEVEL is an original level's number (1..13), any `.nmo` level or a level
project folder (packed first; its route_sectors.json gives the balls).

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

from ballance.autoplay.refine import Refiner  # noqa: E402
from ballance.autoplay.regions import export_edge_costs, export_verified_segments  # noqa: E402
from ballance.autoplay.sim import Sim  # noqa: E402
from ballance.autoplay.solve import Solver, replay_route  # noqa: E402
from ballance.core.nmo import Nmo, add_nmo_argument  # noqa: E402
from ballance.runtime import harness  # noqa: E402
from ballance.runtime.control import resolve_backend  # noqa: E402
from ballance.runtime.run_input import level_source, resolve_run_input  # noqa: E402
from ballance.verify.play import BALLS  # noqa: E402

SEEDS = 3  # searches of a sector by default, each branching its own way
SECTOR_BEAM = 3  # checkpoint states carried between sectors by default


def _parse_args(argv: list[str] | None = None) -> argparse.Namespace:
    parser = argparse.ArgumentParser(description='Seek a level through in the game.')
    parser.add_argument(
        'level', type=level_source,
        help='An original level number (1..13), a .nmo file or a level project folder',
    )
    parser.add_argument('--ball', help='The starting ball (default: the level\'s own, else Wood)')
    parser.add_argument('--game', type=Path, required=True, help='The Ballance folder')
    parser.add_argument('--work', type=Path, required=True, help='Where the game writes')
    parser.add_argument('--tries', type=int, default=20000, help='Most tries per sector search')
    parser.add_argument('--first', type=int, default=1, help='The sector to start at')
    parser.add_argument('--last', type=int, help='The sector to end with')
    parser.add_argument('--book', type=Path, help='What tries taught, kept across levels')
    parser.add_argument('--on', action='store_true', help='Past a sector with no way, try the next')
    parser.add_argument('--quick', action='store_true', help='Keep each way as first found')
    parser.add_argument(
        '--speedrun', action='store_true',
        help='Run full post-solve race, shorten, and sure optimization passes across beam entries',
    )
    parser.add_argument('--again', type=int, default=1, help='Times each sector is sought')
    parser.add_argument(
        '--seeds', type=int, default=SEEDS,
        help=f'Searches of a sector gone on with in turn, the first to arrive kept (default {SEEDS})',
    )
    parser.add_argument('--refine', type=int, default=None, help='Times the way is refined by frames')
    parser.add_argument('--beam', type=int, default=None, help='Beam width for frame-by-frame refiner')
    parser.add_argument(
        '--multiscale', action='store_true',
        help='Use multi-scale hold schedule (8->4->2->1f) and 4->2->1f key-timing polish',
    )
    parser.add_argument(
        '--diagonal', action=argparse.BooleanOptionalAction, default=True,
        help='Allow simultaneous dual-key arrow masks in Refiner (default: on; never rotates camera)',
    )
    parser.add_argument(
        '--sector-beam', type=int, default=None,
        help=f'Pareto-diverse checkpoint states carried between sectors (default {SECTOR_BEAM})',
    )
    parser.add_argument(
        '--pipeline', action=argparse.BooleanOptionalAction, default=None,
        help='Deterministic sliding-window pool dispatch (default: on for >8 workers)',
    )
    parser.add_argument(
        '--best', action='store_true',
        help='Two-stage optimization preset (sector-beam 3, shortcuts 4, multiscale refine 2, beam 6..8)',
    )
    parser.add_argument(
        '--shortcuts', type=int, default=None,
        help='Top-N static shortcut proposals probed per sector (default 0; 4 with --best)',
    )
    parser.add_argument(
        '--export-segments', type=Path, default=None,
        help='Write verified measured segments.json after independent replay passes',
    )
    parser.add_argument(
        '--export-costs', type=Path, default=None,
        help='Write world-coordinate-keyed measured costs.json after independent replay passes',
    )
    parser.add_argument('--route', action='store_true', help='Refine the route WORK already has')
    parser.add_argument(
        '--backend', choices=('auto', 'fork', 'pool'), default='auto',
        help='Simulation backend for search and refinement (default: pool where the nmo has it)',
    )
    parser.add_argument(
        '--workers', type=int, default=None,
        help='Native pool worker count, 1..32 (default: the cores less two, at most 16; 1 for fork)',
    )
    parser.add_argument(
        '--turn', type=int,
        help='States expanded per search round (default: 4 for <=8 workers, workers//2 for >8)',
    )
    parser.add_argument(
        '--at-once', type=int,
        help='Parallel batch width for shorten() (default: 48 for <=8 workers, workers*4 for >8)',
    )
    add_nmo_argument(parser)
    args = parser.parse_args(argv)
    if args.best:
        if args.sector_beam is None:
            args.sector_beam = 3
        if args.refine is None:
            args.refine = 2
        if args.beam is None:
            args.beam = 8 if (args.workers or default_workers()) >= 16 else 6
        if args.shortcuts is None:
            args.shortcuts = 4
        args.multiscale = True
    else:
        if args.sector_beam is None:
            args.sector_beam = SECTOR_BEAM
        if args.refine is None:
            args.refine = 0
        if args.beam is None:
            args.beam = 2
        if args.shortcuts is None:
            args.shortcuts = 0
    if args.workers is not None and not (1 <= args.workers <= 32):
        parser.error('--workers must be between 1 and 32')
    if args.sector_beam < 1:
        parser.error('--sector-beam must be positive')
    if args.refine < 0:
        parser.error('--refine must be non-negative')
    if args.shortcuts < 0:
        parser.error('--shortcuts must be non-negative')
    if args.beam < 1:
        parser.error('--beam must be positive')
    if args.turn is not None and args.turn < 1:
        parser.error('--turn must be positive')
    if args.at_once is not None and args.at_once < 1:
        parser.error('--at-once must be positive')
    if args.workers not in (None, 1) and args.backend == 'fork':
        parser.error('--workers > 1 requires --backend pool')
    if args.backend == 'fork' and os.name != 'posix':
        parser.error('--backend fork requires POSIX; use --backend pool on this platform')
    return args


def default_workers() -> int:
    """Pool workers by default: the machine's cores less two, at most 16."""
    return max(1, min(16, (os.cpu_count() or 3) - 2))


def _resolve_backend(args: argparse.Namespace, nmo: Nmo) -> None:
    """The pool, with a worker for each spare core, where the nmo has it; else fork."""
    args.backend = resolve_backend(nmo, args.backend)
    if args.workers is None:
        args.workers = default_workers() if args.backend == 'pool' else 1


def _read_route_commands(route: Path, opening: list[str]) -> list[str]:
    """Read a saved route.ctl, stripping the opening commands and trailing settle step."""
    lines = [c for c in route.read_text(encoding='utf-8').split('\n') if c]
    return lines[len(opening):-1]


def _write_route(route: Path, opening: list[str], commands: list[str]) -> None:
    route.write_text(
        '\n'.join(opening + commands + ['step 300 0']) + '\n', encoding='utf-8',
    )


def main() -> int:
    args = _parse_args()
    nmo = Nmo(args.nmo)
    _resolve_backend(args, nmo)
    print(f'backend {args.backend}, {args.workers} workers, sector beam {args.sector_beam}, '
          f'{args.seeds} seeds', flush=True)
    began = time.time()
    route, best = args.work / 'route.ctl', args.work / 'best.json'

    def arrived(frame: int) -> None:
        """Notes the frame the route in WORK arrives at: one to beat."""
        best.write_text(json.dumps({'level': level_key, 'frame': frame}), encoding='utf-8')

    run_input = resolve_run_input(args.level, nmo, args.game, sector=args.first, ball=args.ball)
    level_key = str(run_input.level_nmo) if run_input.level_id is None else run_input.level_id
    ball = run_input.ball

    def start(trace=None):
        # The refiner records its input trajectory in one continuous world.
        # Branching candidates must keep file effects private.
        return Sim.start(
            nmo, args.game, run_input.level_nmo, args.work / 'refine', args.first, ball,
            trace=trace, backend='fork' if trace else args.backend,
            workers=1 if trace else args.workers, run_input=run_input,
        )

    want_export = args.export_segments is not None or args.export_costs is not None
    replay_states: list | None = None
    export_labels: list[str] = []
    export_leg_meta: list[tuple[int, int, int | None]] = []

    if args.route:
        probe = Sim.start(
            nmo, args.game, run_input.level_nmo, args.work / 'refine', args.first, ball,
            backend=args.backend, workers=1, run_input=run_input,
        )
        try:
            opening = list(probe.opening)
        finally:
            probe.close()
        commands = _read_route_commands(route, opening)
    else:
        solver = Solver(
            nmo, args.game, args.level, args.work, book=args.book,
            backend=args.backend, workers=args.workers,
            turn=args.turn, at_once=args.at_once,
            pipeline=args.pipeline, sector_beam=args.sector_beam, run_input=run_input,
        )
        optimize = args.speedrun and not args.quick
        solution = solver.solve(
            tries=args.tries, first=args.first, last=args.last, on=args.on,
            shorten=optimize, sure=optimize, race=optimize,
            again_times=args.again, seeds=args.seeds, shortcuts=args.shortcuts,
        )
        opening, commands = solution.opening, solution.commands()[len(solution.opening):]
        export_labels = [lbl for leg in solution.legs for lbl in leg.labels]
        export_leg_meta = [(leg.sector, len(leg.commands), leg.sure) for leg in solution.legs]
        passed = [leg.sector for leg in solution.legs]
        print(
            f'level {level_key}: sectors {passed} of {len(solver.goals)}, '
            f'{"finished" if solution.finished else "not finished"} at frame {solution.frame}, '
            f'{time.time() - began:.0f} s'
        )
        if not solution.legs or solution.missed:
            return 1
        captured: list = [] if want_export else None  # type: ignore[assignment]
        state = solver.replay(solution, args.first, states_out=captured)
        ok = solution.matches_replay(state)
        print(
            f'played again: frame {state.frame}, {state.deaths} deaths, '
            f'{"the same" if ok else "NOT the same"}'
        )
        if not ok or not (solution.finished or args.last):
            return 1
        replay_states = captured
        # the route WORK has is kept if it is a whole one that arrives no later
        kept = json.loads(best.read_text(encoding='utf-8')) if best.is_file() else {}
        whole = solution.finished and args.first == 1
        if whole and kept.get('level') == level_key and kept.get('frame', 1 << 30) <= state.frame:
            print(f'kept the route already here: it arrives at frame {kept["frame"]}')
            commands = _read_route_commands(route, opening)
            replay_states = None
            export_labels = []
            export_leg_meta = []
        else:
            _write_route(route, opening, commands)
            if whole:
                arrived(state.frame)
    guide_commands = list(commands)
    saved_guide_spans = None
    hold_schedule = (8, 4, 2, 1) if args.multiscale else (8, 4)
    for n in range(args.refine):
        began = time.time()
        hold = hold_schedule[min(n, len(hold_schedule) - 1)]
        refiner = Refiner(
            start, commands, args.work, hold=hold, beam=args.beam,
            guide_commands=guide_commands if n > 0 else None,
            multiscale=args.multiscale, diagonal=args.diagonal,
            guide_spans=saved_guide_spans if n > 0 else None,
        )
        refined, frame = refiner.run()
        if saved_guide_spans is None and refiner.steer_guides and refiner.guide_spans:
            saved_guide_spans = refiner.guide_spans
        if frame is not None and refined == commands and args.multiscale:
            polished, p_frame = refiner.polish(commands, frame)
            if p_frame is not None and p_frame < frame:
                refined, frame = polished, p_frame
        if frame is None:
            if args.last is not None:
                break
            print('refinement input did not reach the finish', file=sys.stderr)
            return 1
        ref_states: list | None = [] if want_export else None
        replay = replay_route(
            nmo, args.game, args.level, args.work / 'refined-replay', args.first, refined,
            run_input=run_input, states_out=ref_states,
        )
        if not replay.finished or replay.frame != frame or replay.deaths:
            print(
                f'refined route failed independent replay at frame {replay.frame}',
                file=sys.stderr,
            )
            return 1
        if want_export:
            replay_states = ref_states
            export_labels = []
            export_leg_meta = []
        if refined == commands:
            next_hold = hold_schedule[min(n + 1, len(hold_schedule) - 1)]
            if n + 1 >= args.refine or next_hold >= hold:
                break
            continue
        commands = refined
        _write_route(route, opening, commands)
        if args.first == 1:
            arrived(frame)
        print(
            f'refined {n + 1} (hold={hold}, beam={args.beam}): '
            f'arrives at frame {frame}, {time.time() - began:.0f} s'
        )
    if want_export:
        if replay_states is None or len(replay_states) != len(commands) + 1:
            replay_states = []
            st_exp = replay_route(
                nmo, args.game, args.level, args.work / 'export-replay', args.first, commands,
                run_input=run_input, states_out=replay_states,
            )
            if st_exp.deaths:
                print('export replay incurred deaths; skipping segment/cost export', file=sys.stderr)
                return 1
        seg_doc = export_verified_segments(
            level_key, commands, replay_states,
            labels_list=export_labels, leg_meta=export_leg_meta, first_sector=args.first,
        )
        if args.export_segments is not None:
            args.export_segments.parent.mkdir(parents=True, exist_ok=True)
            args.export_segments.write_text(json.dumps(seg_doc, indent=2) + '\n', encoding='utf-8')
            print(f'segments: {args.export_segments} ({len(seg_doc["segments"])} entries)')
        if args.export_costs is not None:
            cost_doc = export_edge_costs(seg_doc)
            args.export_costs.parent.mkdir(parents=True, exist_ok=True)
            args.export_costs.write_text(json.dumps(cost_doc, indent=2) + '\n', encoding='utf-8')
            print(f'costs: {args.export_costs} ({len(cost_doc["edges"])} entries)')
    # The watched game reads the level and its own runtime files from its write folder.
    watch = args.work / 'watch'
    base = run_input.at(args.first, ball).stage(watch.resolve())
    tables = harness.tables_dir(nmo)
    print(
        f'watch: cd {args.game} && NMO_DATA_DIR={tables} {nmo.executable} behavior run '
        f'--control --window --delta 16.666666 --physics ivp --write {watch.resolve()} '
        f'--path {args.game} --observe Ball_{ball} --steer-object {BALLS} {base} '
        f'< {route} > /dev/null'
    )
    return 0


if __name__ == '__main__':
    sys.exit(main())
