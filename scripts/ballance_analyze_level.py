#!/usr/bin/env python3
"""Static region, cross-sector ball DP, break, and counterfactual mechanism report.

Runs purely on extracted level geometry without starting a physics simulation:

    ballance_analyze_level.py 2 --game ~/Ballance --nmo build/cli/nmo
    ballance_analyze_level.py 2 --game ~/Ballance --sector 3 --without P_Trafo_Paper_01
    ballance_analyze_level.py maps/my-level.nmo --game ~/Ballance --json /tmp/report.json
"""

from __future__ import annotations

import argparse
import json
import math
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from ballance.autoplay.guide import BALL_UP, BALLS, Ways, part_kind  # noqa: E402
from ballance.autoplay.regions import INF_BREAKS, analyze_sector, plan_level_balls  # noqa: E402
from ballance.autoplay.solve import CARRYOVER_GAP, Solver  # noqa: E402
from ballance.autoplay.space import ground_with  # noqa: E402
from ballance.core.nmo import Nmo, add_nmo_argument  # noqa: E402
from ballance.runtime.run_input import level_source, resolve_run_input  # noqa: E402


def _parse_args(argv: list[str] | None = None) -> argparse.Namespace:
    parser = argparse.ArgumentParser(
        description='Static region, ball-DP, break, and counterfactual mechanism diagnostics.',
    )
    parser.add_argument(
        'level', type=level_source,
        help='An original level number (1..13), a .nmo file, or a level project folder',
    )
    parser.add_argument('--game', type=Path, required=True, help='The Ballance installation folder')
    parser.add_argument('--ball', help='Override starting ball (default: the level\'s own)')
    parser.add_argument(
        '--sector', default='all',
        help='Sector number (1..N) or "all" (default: all)',
    )
    parser.add_argument(
        '--without', action='append', default=[], metavar='NAME',
        help='Remove a part, module, part_kind, or transformer (repeatable)',
    )
    parser.add_argument(
        '--lock', action='append', default=[], metavar='NAME',
        help='Lock a mechanism so push/ride/blocked edges cannot be traversed (repeatable)',
    )
    parser.add_argument(
        '--no-mechanisms', action='store_true',
        help='Skip per-mechanism counterfactual sweep for a faster summary',
    )
    parser.add_argument(
        '--json', type=Path, default=None, metavar='PATH',
        help='Write structured JSON diagnostic report to PATH',
    )
    add_nmo_argument(parser)
    return parser.parse_args(argv)


def _fmt_val(val: tuple[int, float]) -> str:
    brk, cost = val
    if brk >= INF_BREAKS or not math.isfinite(cost):
        return 'INF'
    return f'{brk}b/{cost:.0f}'


def _find_sector_start(solver: Solver, sector: int) -> tuple[float, float, float] | None:
    marks = solver.ground.marks
    if sector == 1:
        for obj in solver.scene:
            if 'PS_Levelstart' in obj.groups or obj.name.startswith('PS_'):
                return (obj.at[0], obj.at[1] + BALL_UP, obj.at[2])
        for key, pt in sorted(marks.items()):
            if key.startswith('PS_'):
                return (pt[0], pt[1] + BALL_UP, pt[2])
        return None
    cp_name = solver.goals[sector - 2]
    cp = marks.get(cp_name)
    return (cp[0], cp[1] + BALL_UP, cp[2]) if cp is not None else None


def main(argv: list[str] | None = None) -> int:
    args = _parse_args(argv)
    nmo = Nmo(args.nmo)
    run_input = resolve_run_input(args.level, nmo, args.game, sector=1, ball=args.ball)
    level_key = str(run_input.level_nmo) if run_input.level_id is None else str(run_input.level_id)
    start_ball = run_input.ball
    solver = Solver(
        nmo, args.game, args.level, Path('/tmp/ballance-analyze'),
        run_input=run_input,
    )
    goals = solver.goals
    n_sectors = len(goals)
    if args.sector == 'all':
        target_sectors = list(range(1, n_sectors + 1))
    else:
        try:
            sec_num = int(args.sector)
        except ValueError:
            print(f'invalid --sector: {args.sector!r} (expected 1..{n_sectors} or all)', file=sys.stderr)
            return 2
        if not (1 <= sec_num <= n_sectors):
            print(f'--sector {sec_num} out of range 1..{n_sectors}', file=sys.stderr)
            return 2
        target_sectors = [sec_num]

    # Build static base ways + annotated mechanism ways without launching physics.
    full_ground = solver.ground
    parts = solver.parts
    static_ways = Ways(full_ground, solver.fans, solver.trafos)
    if parts:
        mech_terrain, in_way, on_top = ground_with(solver.scene, [], parts, full=full_ground)
        mech_ways = Ways(
            mech_terrain, solver.fans, solver.trafos, in_way, on_top,
            [(part_kind(p.name), p.at) for p in parts],
            base_ways=static_ways,
        )
    else:
        mech_ways = static_ways

    without = tuple(args.without)
    lock = tuple(args.lock)
    dp_ways = static_ways.without_mechanisms(without=without, lock=lock) if (without or lock) else static_ways
    plan = plan_level_balls(
        dp_ways, full_ground.marks, goals,
        carryover_gap=CARRYOVER_GAP, join_break_slack=1,
        min_sector=min(target_sectors),
    )

    cf_note = ''
    if without:
        cf_note += f' without={list(without)}'
    if lock:
        cf_note += f' lock={list(lock)}'
    print(f'Level {level_key} ({n_sectors} sectors, start={start_ball}, {len(full_ground.layers)} cells, {len(parts)} parts){cf_note}')
    print('Ball DP (exit constraints & downstream tail values):')
    for sec in range(min(target_sectors), n_sectors + 1):
        allowed = plan.allowed_exit_balls.get(sec)
        allow_str = '/'.join(sorted(allowed)) if allowed is not None else 'any'
        tail = plan.tail_value.get(sec + 1)
        tail_str = ' '.join(f'{b[0]}={_fmt_val(tail[b])}' for b in BALLS) if tail else '-'
        print(f'  S{sec} ({goals[sec - 1]}): allow={allow_str:<11s}  tail[{sec + 1}]: {tail_str}')

    sector_reports = []
    for sec in target_sectors:
        start_pt = _find_sector_start(solver, sec)
        goal_pt = full_ground.marks.get(goals[sec - 1])
        if start_pt is None or goal_pt is None:
            print(f'\n[S{sec}] missing start/goal marker')
            continue
        sec_ball = start_ball
        if sec > 1 and args.ball is None:
            prev_allowed = plan.allowed_exit_balls.get(sec - 1)
            if prev_allowed is not None and sec_ball not in prev_allowed:
                sec_ball = sorted(prev_allowed)[0]
        g_balls = plan.allowed_exit_balls.get(sec)
        analysis = analyze_sector(
            mech_ways, start_pt, sec_ball, goal_pt,
            sector=sec, without=without, lock=lock,
            goal_balls=g_balls, evaluate_mechanisms=not args.no_mechanisms,
        )
        sector_reports.append(analysis)
        rc = analysis.region_counts
        cost_str = f'{analysis.total_cost:.0f}' if math.isfinite(analysis.total_cost) else 'INF'
        brk_str = str(analysis.breaks_count) if analysis.breaks_count < INF_BREAKS else 'INF'
        print(
            f'\n[S{sec}] {sec_ball} @ {analysis.start_region} -> {goals[sec - 1]} '
            f'(allow={list(analysis.goal_balls) if analysis.goal_balls else "any"}): '
            f'{"REACHABLE" if analysis.reachable else "UNREACHABLE"} '
            f'breaks={brk_str} cost={cost_str}  SCCs(W={rc["Wood"]},S={rc["Stone"]},P={rc["Paper"]})'
        )
        if analysis.breaks:
            print(f'  Breaks ({len(analysis.breaks)}):')
            for br in analysis.breaks:
                near = f' near={list(br.near_parts)}' if br.near_parts else ''
                print(
                    f'    {br.ball} {br.src_region}->{br.dst_region} '
                    f'gap={br.horiz_gap:.1f} dy={br.delta_y:+.1f} '
                    f'({br.src_at[0]:.0f},{br.src_at[1]:.0f},{br.src_at[2]:.0f})->'
                    f'({br.dst_at[0]:.0f},{br.dst_at[1]:.0f},{br.dst_at[2]:.0f}){near}'
                )
        if analysis.mechanisms:
            active_m = [m for m in analysis.mechanisms if m.status != 'unused']
            unused_n = len(analysis.mechanisms) - len(active_m)
            print(f'  Mechanisms ({len(active_m)} on-path, {unused_n} unused):')
            for m in active_m:
                cf_str = _fmt_val((m.cf_breaks, m.cf_cost))
                base_str = _fmt_val((m.base_breaks, m.base_cost))
                print(f'    [{m.status:<15s}] {m.name} ({m.kind}, {m.mode}): {base_str} -> {cf_str} | {m.causal_edge}')

    if args.json is not None:
        doc = {
            'schema_version': 1,
            'level': level_key,
            'start_ball': start_ball,
            'n_sectors': n_sectors,
            'goals': list(goals),
            'without': list(without),
            'lock': list(lock),
            'allowed_exit_balls': {
                str(s): sorted(v) if v is not None else None
                for s, v in sorted(plan.allowed_exit_balls.items())
            },
            'tail_value': {
                str(s): {
                    b: [v[0] if v[0] < INF_BREAKS else None, round(v[1], 1) if math.isfinite(v[1]) else None]
                    for b, v in vals.items()
                }
                for s, vals in sorted(plan.tail_value.items())
            },
            'sectors': [rep.to_dict() for rep in sector_reports],
        }
        args.json.parent.mkdir(parents=True, exist_ok=True)
        args.json.write_text(json.dumps(doc, indent=2) + '\n', encoding='utf-8')
        print(f'\njson: {args.json}')
    return 0


if __name__ == '__main__':
    sys.exit(main())
