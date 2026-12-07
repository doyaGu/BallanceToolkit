"""Whole-level static topology helpers: cross-sector ball-kind DP."""

from __future__ import annotations

import math
from collections.abc import Sequence
from dataclasses import dataclass

from ..game.catalog import FINISH_BALLOON_ALLOWED_BALLS
from .guide import BALL_UP, BALLS, NOWHERE, Guide, Point3, Ways

INF_BREAKS = 1 << 20
_UNREACHABLE: tuple[int, float] = (INF_BREAKS, math.inf)


def _add_val(a: tuple[int, float], b: tuple[int, float]) -> tuple[int, float]:
    if a[0] >= INF_BREAKS or b[0] >= INF_BREAKS:
        return _UNREACHABLE
    return (a[0] + b[0], a[1] + b[1])


@dataclass(frozen=True, slots=True)
class SectorBallPlan:
    """Backward DP over `(sector, entry_ball -> exit_ball)` transitions across a level.

    `transitions[s][(entry, exit)]` stores `(unknown_breaks, guide_cost)` for sector `s`
    (`2 <= s <= len(goals)`). `tail_value[s][entry]` stores the optimal cumulative
    `(breaks, cost)` from entering sector `s` through finishing the final sector.
    `allowed_exit_balls[s]` (`1 <= s <= len(goals)`) narrows checkpoint/finish arrivals
    when a strict subset of balls avoids downstream soft-locks or overweight finishes.
    """

    transitions: dict[int, dict[tuple[str, str], tuple[int, float]]]
    tail_value: dict[int, dict[str, tuple[int, float]]]
    allowed_exit_balls: dict[int, frozenset[str] | None]


def default_finish_balls(goals: Sequence[str]) -> frozenset[str] | None:
    """Return allowed finish balls for the terminal goal marker, if restricted."""
    if goals and goals[-1].startswith('PE_Balloon'):
        allowed = frozenset(FINISH_BALLOON_ALLOWED_BALLS)
        return allowed if 0 < len(allowed) < len(BALLS) else None
    return None


def _allowed_from_values(
    values: dict[str, tuple[int, float]],
    *,
    carryover_gap: float,
    join_break_slack: int = 0,
    immediate_zero_break: dict[str, float] | None = None,
) -> frozenset[str] | None:
    """Derive strict `allowed_exit_balls` without turning noisy `_join()` costs into hard bans.

    - Unreachable balls (`breaks >= INF_BREAKS`) are always excluded when another ball can finish.
    - When `min_breaks == 0` (entire downstream tail connected with zero synthetic breaks),
      apply `carryover_gap` on real path costs.
    - When `min_breaks > 0`, filter only by break count (`<= min_breaks + join_break_slack`);
      if the immediate next sector itself is 0-break reachable for at least one ball, also apply
      the 1-sector 0-break reachability / `carryover_gap` check (no synthetic `_join()` noise).
    """
    min_breaks = min(tb for tb, _ in values.values())
    if min_breaks >= INF_BREAKS:
        return None
    if min_breaks == 0:
        best_cost = min(tc for tb, tc in values.values() if tb == 0)
        good = {
            ball
            for ball, (tb, tc) in values.items()
            if tb == 0 and tc <= best_cost + carryover_gap
        }
    else:
        max_breaks = min_breaks + max(0, join_break_slack)
        good = {
            ball
            for ball, (tb, _tc) in values.items()
            if tb < INF_BREAKS and tb <= max_breaks
        }
        if immediate_zero_break:
            imm_best = min(
                (immediate_zero_break[b] for b in good if b in immediate_zero_break),
                default=math.inf,
            )
            if math.isfinite(imm_best):
                tight = {
                    b for b in good
                    if immediate_zero_break.get(b, math.inf) <= imm_best + carryover_gap
                }
                if tight:
                    good = tight
    return frozenset(good) if 0 < len(good) < len(BALLS) else None


def plan_level_balls(
    ways: Ways,
    marks: dict[str, Point3],
    goals: Sequence[str],
    *,
    carryover_gap: float = 300.0,
    finish_allowed: frozenset[str] | None = None,
    use_join: bool = True,
    join_break_slack: int = 0,
) -> SectorBallPlan:
    """Compute whole-level backward DP over ball kinds from the final goal back to sector 1.

    Sectors where at least one `(entry, exit)` reaches with 0 synthetic `unknown` breaks
    avoid `_join()` overhead for reachable pairs. Disconnected pairs optionally run
    `Guide.start_from()` so multi-break soft-locks are separated from 0- or 1-break paths.
    If every `(entry, exit)` of a sector is unreachable, downstream values propagate
    unchanged across that sector (ball identity preserved).
    """
    n_sectors = len(goals)
    transitions: dict[int, dict[tuple[str, str], tuple[int, float]]] = {}
    tail_value: dict[int, dict[str, tuple[int, float]]] = {}
    allowed_exit_balls: dict[int, frozenset[str] | None] = {}
    if n_sectors == 0:
        return SectorBallPlan(transitions, tail_value, allowed_exit_balls)

    terminal_allowed = finish_allowed if finish_allowed is not None else default_finish_balls(goals)
    if terminal_allowed is not None and len(terminal_allowed) < len(BALLS):
        tail_value[n_sectors + 1] = {
            ball: (0, 0.0) if ball in terminal_allowed else _UNREACHABLE for ball in BALLS
        }
        allowed_exit_balls[n_sectors] = terminal_allowed if terminal_allowed else None
    else:
        tail_value[n_sectors + 1] = {ball: (0, 0.0) for ball in BALLS}
        allowed_exit_balls[n_sectors] = None

    switch_balls = frozenset(ways.switch.values())
    for sector in range(n_sectors, 1, -1):
        prev_mark = goals[sector - 2]
        goal_mark = goals[sector - 1]
        if prev_mark not in marks or goal_mark not in marks:
            tail_value[sector] = dict(tail_value[sector + 1])
            allowed_exit_balls[sector - 1] = _allowed_from_values(
                tail_value[sector],
                carryover_gap=carryover_gap,
                join_break_slack=join_break_slack,
            )
            continue
        cp = marks[prev_mark]
        start_at: Point3 = (cp[0], cp[1] + BALL_UP, cp[2])
        goal_at = marks[goal_mark]
        sec_trans: dict[tuple[str, str], tuple[int, float]] = {}
        downstream = tail_value[sector + 1]
        # Pass 1: fast 0-break CSR Dijkstra (at most 3 guides per sector, zero _join calls).
        sec_tail: dict[str, tuple[int, float]] = {b: _UNREACHABLE for b in BALLS}
        pending_join: list[tuple[str, str]] = []
        for exit_ball in BALLS:
            if downstream[exit_ball][0] >= INF_BREAKS:
                for entry_ball in BALLS:
                    sec_trans[(entry_ball, exit_ball)] = _UNREACHABLE
                continue
            base_guide = Guide(ways, goal_at, goal_balls=frozenset({exit_ball}))
            for entry_ball in BALLS:
                if entry_ball != exit_ball and exit_ball not in switch_balls:
                    sec_trans[(entry_ball, exit_ball)] = _UNREACHABLE
                    continue
                breaks, rem = base_guide.break_count(start_at, entry_ball, exact=True)
                if breaks < INF_BREAKS and rem < NOWHERE:
                    sec_trans[(entry_ball, exit_ball)] = (breaks, rem)
                    cand = _add_val((breaks, rem), downstream[exit_ball])
                    if cand < sec_tail[entry_ball]:
                        sec_tail[entry_ball] = cand
                else:
                    sec_trans[(entry_ball, exit_ball)] = _UNREACHABLE
                    if use_join:
                        pending_join.append((entry_ball, exit_ball))

        # Pass 2: exact branch-and-bound _join() only where >=1 break can still improve sec_tail.
        for entry_ball, exit_ball in pending_join:
            d_val = downstream[exit_ball]
            if d_val[0] >= INF_BREAKS or 1 + d_val[0] > sec_tail[entry_ball][0]:
                continue
            joined = Guide(ways, goal_at, goal_balls=frozenset({exit_ball}))
            joined.start_from(start_at, entry_ball)
            val = joined.break_count(start_at, entry_ball, exact=True)
            sec_trans[(entry_ball, exit_ball)] = val
            cand = _add_val(val, d_val)
            if cand < sec_tail[entry_ball]:
                sec_tail[entry_ball] = cand
        transitions[sector] = sec_trans

        imm_zero: dict[str, float] = {}
        for entry_ball in BALLS:
            best_z = min(
                (
                    rem
                    for exit_ball in BALLS
                    for brk, rem in (sec_trans[(entry_ball, exit_ball)],)
                    if brk == 0 and math.isfinite(rem)
                ),
                default=math.inf,
            )
            if math.isfinite(best_z):
                imm_zero[entry_ball] = best_z
        if min(v[0] for v in sec_tail.values()) >= INF_BREAKS:
            # Unreachable sector in static geometry: preserve downstream ball preferences.
            sec_tail = dict(downstream)
        tail_value[sector] = sec_tail
        allowed_exit_balls[sector - 1] = _allowed_from_values(
            sec_tail,
            carryover_gap=carryover_gap,
            join_break_slack=join_break_slack,
            immediate_zero_break=imm_zero or None,
        )

    return SectorBallPlan(transitions, tail_value, allowed_exit_balls)
