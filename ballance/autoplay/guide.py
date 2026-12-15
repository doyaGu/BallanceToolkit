"""Which way the goal is, from anywhere on the ground, with any ball.

The Ways of a level are what a ball may do on its ground, as a guess from
the ground's shape and what a ball is: roll to the ground beside it
(search), fly from an edge as a thrown thing flies, the further the more it
falls and with nothing standing in between (flights, from the gravity and
the speeds measured in the game), rise
on a fan as paper, and change at a trafo.  A Guide holds, for a goal, what
it costs from every node with each ball to get there, and the node to go to
next.  Every step has a kind (a roll on open ground, at an edge or along
something narrow; a climb; a fall; a flight by the speed it needs and how far
it falls; a lift; a push, where a part of a mechanism that moves stands in
the way, by the part's kind, and a ride on one; a break crossed somehow, by
the part that moves near it).

Nothing here says the ball can do any of it.  What it tries and fails at is
blamed: the steps ahead of where it failed cost more from then on, for that
ball, and the costs are worked out again, so the guess turns to other ways as
this one keeps failing.  And the kind of step it failed at is counted in a
Book, with the steps it got past: a kind that keeps failing costs more
everywhere, at once, and in the levels after.  A wrong guess costs tries,
never a wrong answer.
Where the ways don't join the start to the goal at all, the nearest ground
across the break is taken to be reachable somehow, at a price (unknown):
the guide always has a way to try.

The costs are worked out from the goal back, and only about as far as where
the ball set out (start_from): further off, a place has no way known.  They
are worked out again at most every SETTLE_TRIES tries of the search (it
tells its tries); till then the blame waits.
"""

from __future__ import annotations

import copy
import heapq
import itertools
import math
import re
from bisect import bisect_left
from collections import defaultdict, deque
from collections.abc import Collection, Iterator, Sequence
from dataclasses import dataclass

import numpy as np

try:
    from scipy.sparse import csr_matrix as _csr_matrix
    from scipy.sparse.csgraph import breadth_first_order as _csgraph_bfs
    from scipy.sparse.csgraph import dijkstra as _csgraph_dijkstra
    from scipy.spatial import cKDTree as _cKDTree
    _HAS_SCIPY = True
except ImportError:  # pragma: no cover - pure-Python fallback
    _HAS_SCIPY = False

from ..game.catalog import FAN_BLOCKER_PREFIXES, mechanism_step_penalty
from .ballistics import (
    BALL_FLIGHT_PARAMS,
    damped_arc_points,
    fall_time_frames,
    hull_gain,
    required_launch_speed,
)
from .book import Book
from .modules import SWITCH_BRIDGE, FanField
from .search import (
    CARRY,
    CLIMB,
    DROP,
    FALL_COST,
    LONG_FALL,
    LONG_FALL_COST,
    STEEP_COST,
    Node,
    nearest,
    neighbours,
)
from .space import SAME, room_and_tops
from .terrain import CELL, MERGE, SEAM, STEEP, Terrain, bridge_seams as _bridge_seams, centre

Point3 = tuple[float, float, float]
BALLS = ('Wood', 'Stone', 'Paper')
_BALL_LEX = ('Paper', 'Stone', 'Wood')  # sorted(BALLS), preserves heap tie-break order
_BALL_TO_LEX = {'Paper': 0, 'Stone': 1, 'Wood': 2}
_CAME_ALL = (2, 1, 0)  # BALLS order ('Wood', 'Stone', 'Paper') in _BALL_LEX indices
_PAPER_LEX = 0
GEO_DISCOUNT = 0.88  # absorbs 8-connected grid factor (<=1.0824) and small corner cuts
GOAL_TRIGGER_RADIUS = 5.0  # checkpoint / balloon trigger margin for admissible B&B
GRAVITY = 0.018  # a frame, a frame: how the ball falls (measured)
EASY = 0.3  # units a frame: a speed the ball has anywhere
FASTEST = 0.75  # the most it is taken to fly off an edge at, by any ball
# and by each: flat out on level ground a wood or stone ball comes to about 0.55 a frame and
# paper to 0.45 (measured); a little more is left for a run down a slope to an edge
TOP_SPEED = {'Wood': 0.6, 'Stone': 0.6, 'Paper': 0.5}
DOUBT = 200.0  # losses taken before any is seen, a unit a frame a flight asks beyond TOP_SPEED
DOUBT_KNEE = 0.20  # smooth quadratic ramp over the first band above TOP_SPEED
SPEED_STEP = 20  # speed quantization bins per unit/frame (0.05 resolution)
RUN_DOWN = 0.35  # more than FASTEST a flight may need, where a run down to it gives the rest
FLIGHT_SPEED_MARGIN = 0.35  # default room for errors in the sampled edge and takeoff tangent
BALL_FLIGHT_MARGIN = {'Wood': 0.30, 'Stone': 0.05, 'Paper': 0.15}
RUN_UP = 25  # cells behind an edge looked along for ground falling to it, a run down to it
LAUNCH_SLOPE_CELLS = 4  # continuous rising cells right behind a rim to infer launch tangent
MAX_LAUNCH_SLOPE = 0.6  # cap on inferred upward takeoff slope
ROLLING = 5.0 / 7.0  # of what a ball loses in height, the part that is speed (a solid ball)
SAG = 1.0  # a ball this far under an edge as it comes to it still gets on
FLIGHT = 36  # cells: the furthest a near-range flight is followed
DROP_BAND_STEP = 8.0  # emit up to two extra deeper landings per ray separated by this drop
DEEP_BAND_COST = 18.0  # modest preference for primary landing before trying secondary deep drops
DAMPED_MIN_FALL = 12.0  # supplement vacuum flights only on deep drops where drag truly diverges
DAMPED_GLIDE_COST = 24.0  # air-control risk cost so risky glides never undercut flat roads
AIR_THRUST_SCALE = 0.85  # conservative air-key duty cycle for mid-air steering
LONG_DROP_MIN_FALL = 15.0  # minimum vertical drop for long-range damped glides beyond FLIGHT
LONG_FLIGHT_CAP = 220.0  # furthest long-drop glide searched (cells)
LONG_DROP_RIM_CELL = 6  # coarse launch bucket (cells) for long-drop representatives
LONG_DROP_LAND_CELL = 6  # coarse landing bucket (cells) for long-drop targets
LONG_DROP_ZONE_CELL = 24  # keep one best long-drop representative per (launch, ball, zone)
LONG_DROP_COST = 24.0  # extra prior cost for long-range glides over normal roads
FLIGHT_TIME_CELLS = 0.45  # equivalent flat-roll cells per airborne frame
LONG_AIR_FRAMES = 60.0  # flights at least this long airborne keep launch rim and key hold
RAYS = 16  # the directions flights are followed in
FLIGHT_COST = 6.0  # a flight, more than its length
SHORT_RUN_COST = 700.0  # flat fast takeoff (>= 0.42) with <= 5 cells of run-up behind rim
FAST_DEEP_FLIGHT_COST = 220.0  # flat near-top-speed blind leap (>= 0.48, >= 18 cells, fall >= 10)
OVERHEAD = 6.0  # ground this much higher than a flight's start is over it, not in its way
CLEAR = 0.5  # ground this much over a flight's curve is in its way
SPEED_COST = 80.0  # a unit a frame faster than EASY it needs
LEVEL = 1.0  # ground this near in height beside a node goes on from it
BEAM_COST = 4.0  # a step along a ridge, times its length: taken where nothing else goes
RAIL_MOUNT_COST = 300.0  # stepping up sideways (>0.55) from a floor/trough onto a rail crest
WALL_CLIMB_COST = 900.0  # 2-cell steep vertical wall Minkowski skirt climb (grade >= 0.72)
MOST_RISE = 1.4  # the most a roll climbs from one cell to the next
LIFT_REACH = 14  # cells: dense near-range radius for higher landings beside a fan
LIFT_MAX_REACH = 36  # cells: extended glide and inter-fan radius (within flight_pad = 38)
LIFT_RISE = 3.0  # a near-range landing must be this much above the approach
LIFT_COST = 20.0
LIFT_GLIDE_COST = 10.0  # extra prior cost for extended or level/descending fan glides
LIFT_MIN_FLAT_DIST = 8.0  # minimum span for level/descending fan glides across gaps
LIFT_BUCKET_CELL = 4  # coarse landing bucket (cells) to bound extended lift edge counts
LIFT_EXIT_SPEED = 0.25  # horizontal speed gained crossing a fan's air column (cardinal base)
LIFT_EXIT_VY = 0.20  # upward velocity leaving a fan's air column
LIFT_THRUST_SCALE = 0.90  # conservative Paper air-key duty cycle during fan glides
LIFT_COAST = 4.25  # the ball's centre can coast above the top of the air volume
SWITCH_COST = 15.0  # a trafo taken
TRAP_TRAFO_COST = 900.0  # a trafo on a steep downhill slope falling straight into void
TRAFO_REACH = 4.3  # the game tests the ball centre in three dimensions
TRAFO_TARGET = 1.6  # the tighter target used by the regular guide
UNKNOWN_COST = (40.0, 3.0, 6.0)  # a break crossed somehow: at least, a cell, a unit climbed
BREAKS = 24  # the most breaks crossed so
BY_PART = 12.0  # a break this near a part that moves is crossed by it
PUSH_COST = 10.0  # a step where a part that moves stands in the way
TALL_BLOCKER = 6.0  # height over the covered ground, beyond ordinary pushable obstacles
BLOCKED_LAUNCH_COST = 4000.0  # a tall body may need a heavier ball to move it
RUN_UP_REACH = 26  # cells on either side of a valley to look for crests
RUN_UP_DROP = 3.0  # a valley deep enough to give the ball speed
RUN_UP_RISE = 1.3  # how much higher the far crest may be
RUN_UP_LEVEL = 0.7  # the road beside a run-up must be at the same height
STONE_GRADE = 0.36  # beyond this, a stone ball needs a run-up
STONE_CLIMB_COST = 400.0
GRADE_CELLS = 4  # measure a slope over several cells to ignore local steps
GRADE_DIP = 0.15  # tolerate small changes from sampling rails and floors
MIN_GRADE = 0.24
MIN_UPHILL = 0.12
GRADE_ALIGN = 0.5  # cos(60 deg): apply sustained slope only to steps climbing into it
GRADE_LIMITS = {'Stone': 0.35, 'Wood': 0.55, 'Paper': math.inf}
GRADE_COST = 140.0  # prefer an easier route, but keep climbs with room for a run-up
BALL_UP = 2.0  # the ball's middle above the floor it rolls on
OFF_GROUND = (12, 3.0)  # cells a ball off the ground counts from a node within; a cell's cost
BLAME_STEPS = 4  # the steps ahead of a failure that are blamed for it
PLACE = (6.0, 4.0)  # a place tries are counted at: across, and up
PLACE_COST = 15.0  # cells a try lost at a place is worth, to a step into it
PLACE_TRUST = 1.0  # wins a place is given before any is seen
PLACE_DEAREST = 450.0  # the most a step into a place is made to cost
SETTLE_AT = 60.0  # blame enough to work the costs out again
SETTLE_TRIES = 160  # tries of the search between two workings out of the costs, at least
SETTLE_PART = 25  # and this part of the tries so far
WIDE = (1.3, 150.0)  # costs are worked out as far as the start's, times this and more
FALLS = (1, 2, 5, 10, 20, 40)  # the bands falls are told apart by
NOWHERE = 1e6  # the cost from where no way is known, before how far off the goal is


_MODUL_ONLY = re.compile(r'^(P_Modul_\d+)(?:_\d+)?$')
TRAFO_BREAK_PENALTY = 25.0  # prefer unknown links that do not jump across a foreign trafo


def part_kind(name: str) -> str:
    """The kind a part is of, from its name: without the placeholder before
    it and the number after it (the plates of a bridge are of one kind)."""
    raw = name.split(':')[-1]
    stripped = raw.rstrip('0123456789_')
    if stripped == 'P_Modul':
        match = _MODUL_ONLY.match(raw)
        if match:
            return match.group(1)
    return stripped


def _is_fan_blocker(part_name: str | None) -> bool:
    if not part_name:
        return False
    pk = part_kind(part_name)
    return pk.startswith(FAN_BLOCKER_PREFIXES)


def _seg_sphere_param(
    ax: float, ay: float, az: float,
    bx: float, by: float, bz: float,
    cx: float, cy: float, cz: float,
    r_sq: float,
) -> float | None:
    """Return closest parameter t in [0, 1] when 3D segment a->b enters sphere (c, sqrt(r_sq))."""
    abx, aby, abz = bx - ax, by - ay, bz - az
    denom = abx * abx + aby * aby + abz * abz
    if denom <= 1e-12:
        dx, dy, dz = ax - cx, ay - cy, az - cz
        return 0.0 if dx * dx + dy * dy + dz * dz < r_sq else None
    t = ((cx - ax) * abx + (cy - ay) * aby + (cz - az) * abz) / denom
    if t < 0.0:
        t = 0.0
    elif t > 1.0:
        t = 1.0
    dx = ax + t * abx - cx
    dy = ay + t * aby - cy
    dz = az + t * abz - cz
    return t if dx * dx + dy * dy + dz * dz < r_sq else None


def _flight_trafo_ball(
    trafos: tuple[tuple[float, float, float, str], ...],
    x0: float, y0: float, z0: float,
    x1: float, y1: float, z1: float,
    arc_lift: float,
    land_switch: str | None,
) -> str | None:
    """If a flight arc enters a trafo sphere (TRAFO_REACH) without ending in one of that
    kind, return the last trafo's ball so foreign balls cannot preserve identity across it."""
    if not trafos:
        return None
    r = TRAFO_REACH
    r_sq = r * r
    x_lo = (x0 if x0 < x1 else x1) - r
    x_hi = (x0 if x0 > x1 else x1) + r
    z_lo = (z0 if z0 < z1 else z1) - r
    z_hi = (z0 if z0 > z1 else z1) + r
    xm = 0.5 * (x0 + x1)
    zm = 0.5 * (z0 + z1)
    c0y = y0 + BALL_UP
    c1y = y1 + BALL_UP
    cmy = 0.75 * y0 + 0.25 * y1 + 0.25 * arc_lift + BALL_UP
    y_lo = min(c0y, cmy, c1y) - r
    y_hi = max(c0y, cmy, c1y) + r
    last_t = -1.0
    last_kind: str | None = None
    for tx, ty, tz, kind in trafos:
        if not (x_lo <= tx <= x_hi and z_lo <= tz <= z_hi and y_lo <= ty <= y_hi):
            continue
        t2 = _seg_sphere_param(xm, cmy, zm, x1, c1y, z1, tx, ty, tz, r_sq)
        if t2 is not None and 1.0 + t2 > last_t:
            last_t = 1.0 + t2
            last_kind = kind
            continue
        t1 = _seg_sphere_param(x0, c0y, z0, xm, cmy, zm, tx, ty, tz, r_sq)
        if t1 is not None and t1 > last_t:
            last_t = t1
            last_kind = kind
    if last_kind is None or last_kind == land_switch:
        return None
    return last_kind


def _band(value: float, bands: tuple) -> float:
    """The first of bands a value is not over (the last, if over all)."""
    return next((b for b in bands if value <= b), bands[-1])


def _flight_allowed(ball: str, kind: tuple) -> bool:
    if kind[0] != 'flight':
        return True
    if len(kind) >= 4 and kind[3] is not None and kind[3] != ball:
        return False
    # The speed band already discounts speed the ground can supply on the way down.
    margin = BALL_FLIGHT_MARGIN.get(ball, FLIGHT_SPEED_MARGIN)
    return kind[1] <= TOP_SPEED[ball] + margin + 1e-9


def _flight_doubt(ball: str, speed: float, scale: float) -> float:
    """Smooth prior losses for flights exceeding nominal ball speed."""
    excess = max(0.0, speed - TOP_SPEED[ball])
    return scale * excess * min(1.0, excess / DOUBT_KNEE)


@dataclass(frozen=True, slots=True)
class Flight:
    speed: float  # horizontal speed at the edge
    air_frames: float = 0.0  # calibrated airborne duration (frames) for damped drops


@dataclass(frozen=True, slots=True)
class Lift:
    x: float
    z: float
    height: float  # minimum centre height for leaving the air column
    ceiling: float


@dataclass(frozen=True, slots=True)
class RollingGraphData:
    """Ball-partitioned static rolling adjacency (flights, lifts, unknown, and foreign trafos excluded)."""

    nodes: list[Node]
    node_to_id: dict[Node, int]
    places: list[Point3]
    switch_ball: list[str | None]
    edges_by_ball: dict[str, tuple[np.ndarray, np.ndarray]]


def _matches_mechanism_spec(name: str, specs: Collection[str]) -> bool:
    """Match a part/trafo name by full name, module prefix before `:`, or `part_kind()`."""
    if not specs:
        return False
    if name in specs:
        return True
    module, sep, leaf = name.partition(':')
    if sep and (module in specs or leaf in specs):
        return True
    return part_kind(name) in specs


@dataclass(slots=True)
class _LongDropBallTop2:
    """Cached top-2 feasible long-drop candidates per `(u_idx, zone_id)` for one ball."""

    u_idx: np.ndarray  # int32 index into _LongDropCache.rim_nodes
    v_idx: np.ndarray  # int32 index into _LongDropCache.land_nodes
    z_id: np.ndarray  # int32 index into _LongDropCache.zones
    zkey: np.ndarray  # int64 sorted u_idx * n_zones + z_id
    vr: np.ndarray  # float64
    rv: np.ndarray  # float64
    fv: np.ndarray  # float64
    tv: np.ndarray  # float64
    bi0: np.ndarray  # int32 min(ui, vi) - 1
    bi1: np.ndarray  # int32 max(ui, vi) + 1
    bj0: np.ndarray  # int32 min(uj, vj) - 1
    bj1: np.ndarray  # int32 max(uj, vj) + 1
    emitted: np.ndarray  # bool


@dataclass(slots=True)
class _LongDropCache:
    """Reusable static long-drop buckets and top-2 candidates for incremental Ways updates."""

    y_min: float
    y_max: float
    rim_buckets: dict[tuple[int, int, int, int], tuple[float, int, Node]]
    rim_nodes: list[Node]
    rim_y: np.ndarray
    land_buckets: dict[tuple[int, int, int], tuple[int, float, Node]]
    land_nodes: list[Node]
    land_y: np.ndarray
    zones: list[tuple[int, int, int]]
    top2_by_ball: tuple[_LongDropBallTop2, _LongDropBallTop2, _LongDropBallTop2] | None


def _empty_ball_top2() -> _LongDropBallTop2:
    ei = np.empty(0, dtype=np.int32)
    el = np.empty(0, dtype=np.int64)
    ef = np.empty(0, dtype=np.float64)
    eb = np.empty(0, dtype=bool)
    return _LongDropBallTop2(ei, ei, ei, el, ef, ef, ef, ef, ei, ei, ei, ei, eb)


def _max_reach_vec(drop_caps: np.ndarray) -> np.ndarray:
    """Vectorized upper bound on horizontal reach across all balls for flat takeoff (vy0=0)."""
    out = np.zeros(len(drop_caps), dtype=np.float64)
    if len(drop_caps) == 0:
        return out
    max_v0 = max(TOP_SPEED.values())
    cap_dist = LONG_FLIGHT_CAP * CELL
    sqrt2 = math.sqrt(2.0)
    f_eff = drop_caps + SAG
    for b_name in BALLS:
        bp = BALL_FLIGHT_PARAMS[b_name]
        t_cap = fall_time_frames(f_eff, 0.0, bp)
        valid = np.isfinite(t_cap) & (t_cap > 0.0)
        if np.any(valid):
            tv = t_cap[valid]
            kb = bp.drag
            a_int = -np.expm1(-np.minimum(kb * tv, 700.0)) / kb
            s_disp = bp.air_accel * AIR_THRUST_SCALE * sqrt2 * (tv - a_int) / kb
            reach_b = np.maximum(0.0, max_v0 * a_int + s_disp)
            out[valid] = np.maximum(out[valid], reach_b)
    return np.minimum(out, cap_dist)


_SQRT2 = math.sqrt(2.0)
# Per-ball exact algebraic constants for vy0=0 reach upper bound:
#   r <= v_lim * min(1/k, sqrt(2*(f+SAG)/g)) + (a * AIR_THRUST_SCALE * gain / g) * (f+SAG) + eps
_LONG_DROP_BALL_BOUNDS: tuple[tuple[str, float, float, float, float, float], ...] = tuple(
    (
        b_name,
        TOP_SPEED[b_name] + 1e-6,
        1.0 / BALL_FLIGHT_PARAMS[b_name].drag,
        2.0 / BALL_FLIGHT_PARAMS[b_name].gravity,
        BALL_FLIGHT_PARAMS[b_name].air_accel * AIR_THRUST_SCALE / BALL_FLIGHT_PARAMS[b_name].gravity,
        BALL_FLIGHT_PARAMS[b_name].air_accel * AIR_THRUST_SCALE * _SQRT2 / BALL_FLIGHT_PARAMS[b_name].gravity,
    )
    for b_name in BALLS
)


def _fan_glide_drop(
    dx: float,
    dz: float,
    hx: float,
    hz: float,
    *,
    extra_entry: float = 0.0,
) -> float:
    """Minimum vertical drop (units) Paper loses gliding `(dx, dz)` out of a fan column.

    `hx, hz` are the source air column's half-extents expanded by `BALL_UP`. Uses the
    calibrated linear-damped Paper dynamics from `ballistics.BALL_FLIGHT_PARAMS`.
    """
    dist = math.hypot(dx, dz)
    if dist <= 1e-9:
        return 0.0
    ux, uz = abs(dx) / dist, abs(dz) / dist
    gain = 1.0 / max(ux, uz)
    r_exit = min(hx / max(ux, 1e-9), hz / max(uz, 1e-9))
    free_d = dist - r_exit - extra_entry
    if free_d <= 0.0:
        return 0.0
    params = BALL_FLIGHT_PARAMS['Paper']
    k = params.drag
    vt = params.gravity / k
    v0 = LIFT_EXIT_SPEED * gain
    cruise = params.air_accel * LIFT_THRUST_SCALE * gain / k
    t = free_d / max(cruise, 1e-6)
    for _ in range(8):
        kt = min(k * t, 700.0)
        e = math.exp(-kt)
        a_int = -math.expm1(-kt) / k
        f_val = v0 * a_int + cruise * (t - a_int) - free_d
        df = v0 * e + cruise * (1.0 - e)
        if df < 1e-12:
            break
        t = max(0.0, t - f_val / df)
        if abs(f_val) < 1e-7:
            break
    a_int = -math.expm1(-min(k * t, 700.0)) / k
    return max(0.0, vt * t - (LIFT_EXIT_VY + vt) * a_int)


def _trafo_is_cliff_trap(
    layers: dict[tuple[int, int], list[float]],
    tx: float,
    ty: float,
    tz: float,
    kind: str,
) -> bool:
    """Whether a stationary ball centered on a trafo slides down a steep slope into void."""
    limit = GRADE_LIMITS.get(kind)
    if limit is None:
        return False
    ci, cj = math.floor(tx / CELL), math.floor(tz / CELL)
    hs0 = layers.get((ci, cj))
    if not hs0:
        return False
    h0 = min(hs0, key=lambda h: abs(h - ty))
    for di, dj in ((1, 0), (-1, 0), (0, 1), (0, -1)):
        h_p = layers.get((ci + 2 * di, cj + 2 * dj))
        h_m = layers.get((ci - 2 * di, cj - 2 * dj))
        if not (h_p and h_m):
            continue
        hp = min(h_p, key=lambda h: abs(h - h0))
        hm = min(h_m, key=lambda h: abs(h - h0))
        if abs(hp - h0) >= 2.5 or abs(hm - h0) >= 2.5:
            continue
        if (hm - hp) / (4.0 * CELL) <= limit:
            continue
        prev = h0
        for step in range(1, 8):
            hs = layers.get((ci + step * di, cj + step * dj))
            cand = [h for h in hs if prev - 3.5 <= h <= prev + 1.0] if hs else ()
            if not cand:
                if not hs or not any(prev - 8.0 <= h < prev - 3.5 for h in hs):
                    return True
                break
            prev = min(cand, key=lambda h: abs(h - prev))
    return False


def _unstable_flight_endpoint(
    on_top: dict[Node, str], node: Node, step: Node, speed: float = 1.0, fall: float = 0.0,
) -> bool:
    """Reject active ballistic flights launching from or landing on free-pivoting flap blades,
    while preserving near-zero-speed vertical drops through opened trapdoors."""
    if speed <= 0.1 and fall >= 3.0:
        return False
    a = on_top.get(node)
    if a is not None and part_kind(a) == 'P_Modul_19_Flaps':
        return True
    b = on_top.get(step)
    return b is not None and part_kind(b) == 'P_Modul_19_Flaps'


def _is_smooth_curved_ramp(
    layers_get, i: int, j: int, cx: int, cz: int, h: float, hh: float,
) -> bool:
    """True when (i,j,h) -> (i+cx,j+cz,hh) continues a >=5-cell smooth monotonic ramp
    (e.g. a concave quarter-pipe / ski-jump) rather than a 2-cell vertical wall skirt."""
    prev_rise = hh - h
    if prev_rise <= 0.35:
        return False
    cur_h = h
    for step in range(1, 5):
        phs = layers_get((i - step * cx, j - step * cz))
        if not phs:
            return False
        ph = phs[0] if len(phs) == 1 else min(phs, key=lambda v: abs(v - cur_h))
        r = cur_h - ph
        if r < 0.20 or abs(prev_rise - r) > 0.35:
            return False
        prev_rise = r
        cur_h = ph
    return True


def _is_wall_skirt_climb(
    layers_get, i: int, j: int, di: int, dj: int, h: float, hh: float, step_len: float,
) -> bool:
    """Whether (i,j,h) -> (i+di,j+dj,hh) climbs a 2-cell vertical wall Minkowski skirt
    (including diagonal zig-zags aligned with a cardinal wall normal)."""
    rise = hh - h
    if rise <= 0.35:
        return False
    checks = ((di, dj, step_len),) if (di == 0 or dj == 0) else (
        (di, dj, step_len), (di, 0, CELL), (0, dj, CELL),
    )
    if any(
        _is_smooth_curved_ramp(
            layers_get, i, j, cx, cz, h,
            hh if (cx == di and cz == dj) else (
                (h1s[0] if len(h1s) == 1 else min(h1s, key=lambda v: abs(v - h)))
            ),
        )
        for cx, cz, _ in checks
        if (cx == di and cz == dj) or (h1s := layers_get((i + cx, j + cz)))
    ):
        return False
    if rise > 0.85:
        # Steep single-cell jump (>= 0.85) that continues climbing on any forward neighbor
        # (total >= 1.55 in two steps) is a rounded vertical brick wall corner.
        ni, nj = i + di, j + dj
        for fi, fj in ((1, 0), (-1, 0), (0, 1), (0, -1)):
            if fi * di + fj * dj < 0:
                continue
            fhs = layers_get((ni + fi, nj + fj))
            if fhs:
                fh = fhs[0] if len(fhs) == 1 else min(fhs, key=lambda v: abs(v - hh))
                if fh - hh >= 0.35 and fh - h >= 1.55:
                    return True
    for cx, cz, clen in checks:
        min_two = 1.44 * clen  # grade >= 0.72 across 2 consecutive rising steps
        h1 = hh if (cx == di and cz == dj) else None
        if h1 is None:
            h1s = layers_get((i + cx, j + cz))
            if h1s:
                h1 = h1s[0] if len(h1s) == 1 else min(h1s, key=lambda v: abs(v - h))
        if h1 is not None and h1 - h > 0.35:
            h2s = layers_get((i + 2 * cx, j + 2 * cz))
            if h2s:
                h2 = h2s[0] if len(h2s) == 1 else min(h2s, key=lambda v: abs(v - h1))
                if h2 - h1 > 0.35 and h2 - h >= min_two:
                    return True
        if cx == di and cz == dj:
            h0s = layers_get((i - cx, j - cz))
            if h0s:
                h0 = h0s[0] if len(h0s) == 1 else min(h0s, key=lambda v: abs(v - h))
                if h - h0 > 0.35 and hh - h0 >= min_two:
                    return True
        else:
            # Diagonal step landing on a cell whose cardinal predecessor rose steeply too.
            h0s = layers_get((i + di - cx, j + dj - cz))
            if h0s:
                h0 = h0s[0] if len(h0s) == 1 else min(h0s, key=lambda v: abs(v - hh))
                if hh - h0 > 0.35:
                    h00s = layers_get((i + di - 2 * cx, j + dj - 2 * cz))
                    if h00s:
                        h00 = h00s[0] if len(h00s) == 1 else min(h00s, key=lambda v: abs(v - h0))
                        if h0 - h00 > 0.35 and hh - h00 >= min_two:
                            return True
    return False


def _fan_path_clear(
    ground: Terrain,
    x0: float,
    z0: float,
    y_exit: float,
    x1: float,
    z1: float,
    y_land: float,
) -> bool:
    """Reject extended fan glides whose concave-down arc meets a solid wall or high deck."""
    dx, dz = x1 - x0, z1 - z0
    dist = math.hypot(dx, dz)
    if dist <= 5.5:
        return True
    ux, uz = dx / dist, dz / dist
    layers = ground.layers
    spans = ground.spans
    hi_cap = max(y_exit, y_land) - BALL_UP + OVERHEAD
    r = 2.5
    end_r = dist - 2.0
    inv_d = 1.0 / dist
    seen: tuple[int, int] | None = None
    while r < end_r:
        ci = math.floor((x0 + ux * r) / CELL)
        cj = math.floor((z0 + uz * r) / CELL)
        if (ci, cj) != seen:
            seen = (ci, cj)
            t = r * inv_d
            # y_exit/y_land are ball centres; Terrain layers/spans are ball-bottom heights.
            y_bot = y_exit + (y_land - y_exit) * (t * t) - BALL_UP
            sp = spans.get((ci, cj))
            if sp:
                for under, top in sp:
                    if under < y_bot + CLEAR and top > y_bot + 1.2:
                        return False
            hs = layers.get((ci, cj))
            if hs:
                for h in hs:
                    if y_bot + 1.2 < h < hi_cap:
                        return False
        r += 1.5
    return True


def _representative_feet(
    feet: list[tuple[Node, float, int]],
    fx: float,
    fz: float,
) -> list[tuple[Node, float, int]]:
    """Pick the foot closest to `(fx, fz)` in each 8-connected `(fkind, height)` component."""
    if len(feet) <= 1:
        return list(feet)
    by_cell: dict[tuple[int, int], list[int]] = {}
    for idx, (foot, _, _) in enumerate(feet):
        by_cell.setdefault((foot[0], foot[1]), []).append(idx)
    visited = [False] * len(feet)
    reps: list[tuple[Node, float, int]] = []
    for start in range(len(feet)):
        if visited[start]:
            continue
        visited[start] = True
        stack = [start]
        best = start
        bf = feet[start][0]
        best_d = (centre(bf[0]) - fx) ** 2 + (centre(bf[1]) - fz) ** 2
        while stack:
            cur = stack.pop()
            (ci, cj, _), ch, ck = feet[cur]
            for di in (-1, 0, 1):
                for dj in (-1, 0, 1):
                    for nxt in by_cell.get((ci + di, cj + dj), ()):
                        if visited[nxt]:
                            continue
                        nf, nh, nk = feet[nxt]
                        if nk == ck and abs(nh - ch) <= MOST_RISE:
                            visited[nxt] = True
                            stack.append(nxt)
                            nd = (centre(nf[0]) - fx) ** 2 + (centre(nf[1]) - fz) ** 2
                            if nd < best_d or (nd == best_d and nf < feet[best][0]):
                                best = nxt
                                best_d = nd
        reps.append(feet[best])
    return reps


class Ways:
    """What a ball may do on a ground: to each node, the nodes it is come to
    from, at what cost and by which kind of step (back; lifts for paper
    alone), the ball a node changes it to (switch), and the nodes at the
    ground's edges (rim)."""

    def __init__(
        self, ground: Terrain, fans: list[FanField] = (), trafos: dict[str, Point3] | None = None,
        in_way: dict[Node, str] | None = None, on_top: dict[Node, str] | None = None,
        loose: list[tuple[str, Point3]] = (), *, base_ways: Ways | None = None,
    ) -> None:
        """in_way and on_top: the nodes a part that moves stands in the way
        of, and those on one (space.ground_with), by the part's name; loose:
        those parts, kind and place."""
        self.ground, self.loose = ground, list(loose)
        self.momentum = False
        self.terrain_search = True
        self.omitted: frozenset[str] = frozenset()
        self.in_way, self.on_top = dict(in_way or {}), dict(on_top or {})
        self.dead: set[Node] = set()  # nodes on parts no longer there
        self.switch: dict[Node, str] = {}
        self.targets: dict[Node, str] = {}
        self.trap_switch: set[Node] = set()
        trafo_list: list[tuple[float, float, float, str]] = []
        for name, at in (trafos or {}).items():
            kind = name.split('_')[2]
            trafo_list.append((float(at[0]), float(at[1]), float(at[2]), kind))
            is_trap = _trafo_is_cliff_trap(ground.layers, at[0], at[1], at[2], kind)
            for i in range(math.floor((at[0] - TRAFO_REACH) / CELL),
                           math.floor((at[0] + TRAFO_REACH) / CELL) + 1):
                for j in range(math.floor((at[2] - TRAFO_REACH) / CELL),
                               math.floor((at[2] + TRAFO_REACH) / CELL) + 1):
                    for k, h in enumerate(ground.layers.get((i, j), ())):
                        node_t = (i, j, k)
                        if math.dist((centre(i), h + BALL_UP, centre(j)), at) < TRAFO_REACH:
                            self.switch[node_t] = kind
                            if is_trap:
                                self.trap_switch.add(node_t)
                            else:
                                self.trap_switch.discard(node_t)
                        if abs(h - at[1]) < 4.0 and math.hypot(
                            centre(i) - at[0], centre(j) - at[2]
                        ) < TRAFO_TARGET:
                            self.targets[node_t] = kind
        self.trafos: tuple[tuple[float, float, float, str], ...] = tuple(trafo_list)
        self.trafo_names: dict[str, Point3] = {
            name: (float(at[0]), float(at[1]), float(at[2]))
            for name, at in (trafos or {}).items()
        }
        self.kinds: list[tuple] = []
        self._kinds: dict[tuple, int] = {}
        self.back: dict[Node, list[tuple[Node, float, int]]] = defaultdict(list)
        self.lifts: dict[Node, list[tuple[Node, float, int]]] = defaultdict(list)
        self.lift_conditions: dict[tuple[Node, Node], Lift] = {}
        self._lift_costs: dict[tuple[Node, Node], float] = {}
        fans_list = list(fans)
        self._flight_records: list[tuple[Node, Node, float, float, float, float, str | None, float]] | None = None
        self._long_flight_records: list[tuple[Node, Node, float, float, float, float, str | None, float]] | None = None
        self._long_drop_cache: _LongDropCache | None = None
        self._near_flight_count: int = 0
        self._flight_nodes_ij: tuple[np.ndarray, np.ndarray] | None = None
        self._flight_steps_ij: tuple[np.ndarray, np.ndarray] | None = None
        self._flight_edge_ck: list[tuple[float, int]] | None = None
        self._fan_lifts: list[tuple[FanField, list[tuple[Node, Node, float, int, Lift]]]] | None = None
        self.flight_conditions_ball: dict[tuple[Node, Node, str], Flight] = {}
        layers = ground.layers
        if (
            base_ways is not None
            and not ground.tangents
            and not base_ways.ground.tangents
            and base_ways.trafos == self.trafos
            and base_ways._flight_records is not None
            and base_ways._flight_nodes_ij is not None
            and base_ways._fan_lifts is not None
            and not base_ways.in_way
            and not base_ways.on_top
            and base_ways.terrain_search == self.terrain_search
            and base_ways.momentum == self.momentum
            and self._init_from_base(base_ways, fans_list)
        ):
            self._index: _WaysIndex | None = None
            self._delta: tuple[Ways, set[Node], set[Node], set[Node]] | None = None
            self._flight_spatial_cache: tuple | None = None
            self._regular_cache: Ways | None = None
            self._safe_single_cache: tuple[float, dict[tuple[int, int], float]] | None = None
            return
        self.grades = self._grades()
        self.width: dict[Node, int] = {}
        width_map = self.width
        layers_get = layers.get
        rails = ground.rails
        open_k = self.kind(('roll', 'open'))
        edge_k = self.kind(('roll', 'edge'))
        narrow_k = self.kind(('roll', 'narrow'))
        beam_k = self.kind(('roll', 'beam'))
        level_th = LEVEL
        dirs8 = ((-1, -1), (-1, 0), (-1, 1), (0, -1), (0, 1), (1, -1), (1, 0), (1, 1))
        for (i, j), heights in layers.items():
            for k, h in enumerate(heights):
                if (i, j, h) in rails:
                    width_map[(i, j, k)] = beam_k
                else:
                    level = 0
                    for di, dj in dirs8:
                        hs = layers_get((i + di, j + dj))
                        if hs:
                            if len(hs) == 1:
                                if abs(hs[0] - h) <= level_th:
                                    level += 1
                            else:
                                for hh in hs:
                                    if abs(hh - h) <= level_th:
                                        level += 1
                                        break
                    width_map[(i, j, k)] = open_k if level == 8 else edge_k if level >= 5 else narrow_k

        if not ground.tangents:
            self._build_roll_edges(beam_k)
        else:
            for (i, j), heights in layers.items():
                for k, h in enumerate(heights):
                    for step, cost in neighbours(ground, (i, j, k)):
                        rise = layers[step[:2]][step[2]] - h
                        if rise > MOST_RISE:
                            # where a ball can rest, a step it can take is a slope; a height this
                            # much over the cell beside is another floor (a rail's next turn, a ledge)
                            continue
                        node = (i, j, k)
                        self.back[step].append((node, *self._step(node, step, rise, cost)))
        self._seesaw_bridges()
        self.rim: set[Node] = set()
        self.flights: list[tuple[Node, Node]] = []
        self.flight_conditions: dict[tuple[Node, Node], Flight] = {}
        covered = {}
        for node, part in self.in_way.items():
            covered[part] = max(covered.get(part, -math.inf), self.place(node)[1])
        self.blockers = {
            part for node, part in self.on_top.items()
            if self.place(node)[1] - covered.get(part, math.inf) >= TALL_BLOCKER
        }
        save_records = base_ways is None and not self.in_way and not self.on_top and not ground.tangents
        records: list[tuple[Node, Node, float, float, float, float, str | None, float]] | None = [] if save_records else None
        edge_ck: list[tuple[float, int]] | None = [] if save_records else None
        flight_iter = (
            self._flights_from_base(base_ways)
            if base_ways is not None and base_ways.trafos == self.trafos and base_ways._flight_records is not None
            else self._flights()
        )
        for rec in flight_iter:
            node, step, cost, speed, raw_speed, fall, only_ball, air_frames = rec
            if records is not None:
                records.append(rec)
            elif self.on_top and _unstable_flight_endpoint(self.on_top, node, step, speed, fall):
                continue
            kind = self._flight_edge_kind(node, speed, fall, only_ball, air_frames)
            if fall < 1.0 and self.width.get(step) == beam_k:
                cost += RAIL_MOUNT_COST
            if edge_ck is not None:
                edge_ck.append((cost, kind))
            self.back[step].append((node, cost, kind))
            self.flights.append((node, step))
            self._record_flight_condition(node, step, raw_speed, only_ball, air_frames)
        self._near_flight_count = len(self.flights)
        long_cache_box: list[_LongDropCache] | None = [] if save_records else None
        long_records: list[tuple[Node, Node, float, float, float, float, str | None, float]] = (
            list(self._long_drop_flights(save_cache=long_cache_box)) if not ground.tangents else []
        )
        for node, step, cost, speed, raw_speed, fall, only_ball, air_frames in long_records:
            if self.on_top and _unstable_flight_endpoint(self.on_top, node, step, speed, fall):
                continue
            kind = self._flight_edge_kind(node, speed, fall, only_ball, air_frames)
            self.back[step].append((node, cost, kind))
            self.flights.append((node, step))
            self._record_flight_condition(node, step, raw_speed, only_ball, air_frames)
        if records is not None:
            self._flight_records = records
            self._long_flight_records = long_records
            self._long_drop_cache = long_cache_box[0] if long_cache_box else None
            self._flight_edge_ck = edge_ck
            self._flight_nodes_ij = (
                np.array([r[0][0] for r in records], dtype=np.int32),
                np.array([r[0][1] for r in records], dtype=np.int32),
            )
            self._flight_steps_ij = (
                np.array([r[1][0] for r in records], dtype=np.int32),
                np.array([r[1][1] for r in records], dtype=np.int32),
            )
            fan_lifts: list[tuple[FanField, list[tuple[Node, Node, float, int, Lift]]]] = []
            for fan in fans_list:
                collected: list[tuple[Node, Node, float, int, Lift]] = []
                self._lift(fan, all_fans=fans_list, collect=collected)
                fan_lifts.append((fan, collected))
            self._fan_lifts = fan_lifts
        else:
            for fan in fans_list:
                self._lift(fan, all_fans=fans_list)
        self._index: _WaysIndex | None = None
        self._delta: tuple[Ways, set[Node], set[Node], set[Node]] | None = None
        self._flight_spatial_cache: tuple | None = None
        self._regular_cache: Ways | None = None
        self._safe_single_cache: tuple[float, dict[tuple[int, int], float]] | None = None

    def _init_from_base(self, base_ways: Ways, fans: Iterable[FanField]) -> bool:
        """Incrementally construct Ways from static base_ways by recomputing only dirty neighborhoods."""
        ground = self.ground
        layers = ground.layers
        spans = ground.spans
        rails = ground.rails
        base_layers = base_ways.ground.layers
        base_spans = base_ways.ground.spans
        base_rails = base_ways.ground.rails
        if not layers:
            return False
        changed_cells: set[tuple[int, int]] = set()
        for c, hs in layers.items():
            if base_layers.get(c) != hs or base_spans.get(c) != spans.get(c):
                changed_cells.add(c)
        for c in base_layers:
            if c not in layers:
                changed_cells.add(c)
        if spans is not base_spans:
            for c in spans.keys() ^ base_spans.keys():
                changed_cells.add(c)
            for c, sp in spans.items():
                if c not in layers and base_spans.get(c) != sp:
                    changed_cells.add(c)
        if rails != base_rails:
            for ci, cj, _ in rails ^ base_rails:
                changed_cells.add((ci, cj))
        part_cells: set[tuple[int, int]] = {(n[0], n[1]) for n in self.in_way}
        part_cells.update((n[0], n[1]) for n in self.on_top)
        dirty_core = changed_cells | part_cells
        fans_list = list(fans)
        base_fan_map = {f: recs for f, recs in (base_ways._fan_lifts or ())}

        self.kinds = list(base_ways.kinds)
        self._kinds = dict(base_ways._kinds)
        if not dirty_core:
            self.width = dict(base_ways.width)
            self.grades = dict(base_ways.grades)
            self.back = defaultdict(list, base_ways.back)
            self.rim = set(base_ways.rim)
            self.flights = list(base_ways.flights)
            self._near_flight_count = base_ways._near_flight_count
            self.flight_conditions = dict(base_ways.flight_conditions)
            self.flight_conditions_ball = dict(base_ways.flight_conditions_ball)
            self.blockers = set()
            same_fans = (
                len(fans_list) == len(base_fan_map)
                and all(f in base_fan_map for f in fans_list)
            )
            if same_fans:
                self.lifts = defaultdict(list, base_ways.lifts)
                self.lift_conditions = dict(base_ways.lift_conditions)
                self._lift_costs = dict(base_ways._lift_costs)
            else:
                for fan in fans_list:
                    self._lift(fan, all_fans=fans_list)
            return True

        all_cells = layers.keys()
        min_i = min(c[0] for c in all_cells)
        max_i = max(c[0] for c in all_cells)
        min_j = min(c[1] for c in all_cells)
        max_j = max(c[1] for c in all_cells)
        for ci, cj in dirty_core:
            if ci < min_i:
                min_i = ci
            if ci > max_i:
                max_i = ci
            if cj < min_j:
                min_j = cj
            if cj > max_j:
                max_j = cj
        span_i = max_i - min_i + 1
        span_j = max_j - min_j + 1
        if span_i * span_j > 20_000_000:
            return False

        def dilate_mask(cells_set: set[tuple[int, int]], pad: int) -> np.ndarray:
            mark = np.zeros((span_i, span_j), dtype=np.int32)
            if not cells_set:
                return mark.astype(bool)
            mark[
                np.array([c[0] - min_i for c in cells_set], dtype=np.int32),
                np.array([c[1] - min_j for c in cells_set], dtype=np.int32),
            ] = 1
            cs0 = np.zeros((span_i + 1, span_j), dtype=np.int32)
            np.cumsum(mark, axis=0, out=cs0[1:])
            dil0 = (
                cs0[np.minimum(span_i, np.arange(span_i) + pad + 1)]
                - cs0[np.maximum(0, np.arange(span_i) - pad)]
                > 0
            ).astype(np.int32)
            cs1 = np.zeros((span_i, span_j + 1), dtype=np.int32)
            np.cumsum(dil0, axis=1, out=cs1[:, 1:])
            return (
                cs1[:, np.minimum(span_j, np.arange(span_j) + pad + 1)]
                - cs1[:, np.maximum(0, np.arange(span_j) - pad)]
            ) > 0

        # 1) Incremental width (Chebyshev radius 1 around changed_cells).
        self.width = dict(base_ways.width)
        open_k = self._kinds[('roll', 'open')]
        edge_k = self._kinds[('roll', 'edge')]
        narrow_k = self._kinds[('roll', 'narrow')]
        beam_k = self._kinds[('roll', 'beam')]
        layers_get = layers.get
        level_th = LEVEL
        dirs8 = ((-1, -1), (-1, 0), (-1, 1), (0, -1), (0, 1), (1, -1), (1, 0), (1, 1))
        if changed_cells:
            width_dirty: set[tuple[int, int]] = set()
            for ci, cj in changed_cells:
                old_n = len(base_layers.get((ci, cj), ()))
                new_n = len(layers.get((ci, cj), ()))
                for k in range(new_n, old_n):
                    self.width.pop((ci, cj, k), None)
                for di in (-1, 0, 1):
                    for dj in (-1, 0, 1):
                        nc = (ci + di, cj + dj)
                        if nc in layers:
                            width_dirty.add(nc)
            width_map = self.width
            for i, j in width_dirty:
                for k, h in enumerate(layers[(i, j)]):
                    if (i, j, h) in rails:
                        width_map[(i, j, k)] = beam_k
                    else:
                        level = 0
                        for di, dj in dirs8:
                            hs = layers_get((i + di, j + dj))
                            if hs:
                                if len(hs) == 1:
                                    if abs(hs[0] - h) <= level_th:
                                        level += 1
                                else:
                                    for hh in hs:
                                        if abs(hh - h) <= level_th:
                                            level += 1
                                            break
                        width_map[(i, j, k)] = (
                            open_k if level == 8 else edge_k if level >= 5 else narrow_k
                        )

        # 2) Incremental grades (Chebyshev radius GRADE_CELLS around changed_cells).
        self.grades = dict(base_ways.grades)
        if changed_cells:
            if len(changed_cells) <= 1024:
                grade_dirty: set[tuple[int, int]] = set()
                for ci, cj in changed_cells:
                    for di in range(-GRADE_CELLS, GRADE_CELLS + 1):
                        for dj in range(-GRADE_CELLS, GRADE_CELLS + 1):
                            nc = (ci + di, cj + dj)
                            if nc in layers:
                                grade_dirty.add(nc)
            else:
                gmask = dilate_mask(changed_cells, GRADE_CELLS)
                grade_dirty = {c for c in layers if gmask[c[0] - min_i, c[1] - min_j]}
            for ci, cj in grade_dirty | changed_cells:
                old_n = len(base_layers.get((ci, cj), ()))
                for k in range(old_n):
                    self.grades.pop((ci, cj, k), None)
            self.grades.update(self._grades(only_cells=grade_dirty))

        # 3) Incremental roll edges + clean flights.
        step_radius = GRADE_CELLS + CARRY
        if changed_cells:
            if len(changed_cells) <= 512:
                step_dirty: set[tuple[int, int]] = set()
                for ci, cj in changed_cells:
                    for di in range(-step_radius, step_radius + 1):
                        for dj in range(-step_radius, step_radius + 1):
                            nc = (ci + di, cj + dj)
                            if nc in layers:
                                step_dirty.add(nc)
            else:
                smask = dilate_mask(changed_cells, step_radius)
                step_dirty = {c for c in layers if smask[c[0] - min_i, c[1] - min_j]}
        else:
            step_dirty = set()
        for c in part_cells:
            if c in layers:
                step_dirty.add(c)
        src_dirty: set[tuple[int, int]] = set()
        for ci, cj in step_dirty:
            for di in range(-CARRY, CARRY + 1):
                for dj in range(-CARRY, CARRY + 1):
                    nc = (ci + di, cj + dj)
                    if nc in layers:
                        src_dirty.add(nc)

        # Only changed terrain cells affect run-up/flight geometry (within max(FLIGHT, RUN_UP) + 2);
        # unchanged part_cells only need launch-node blocked-launch classification (radius 0).
        flight_pad = max(FLIGHT, RUN_UP) + 2
        flight_dirty = dilate_mask(changed_cells, flight_pad)
        if part_cells:
            for ci, cj in part_cells:
                flight_dirty[ci - min_i, cj - min_j] = True

        self.back = defaultdict(list, base_ways.back)
        owned_back: set[Node] = set()
        for ci, cj in changed_cells:
            old_n = len(base_layers.get((ci, cj), ()))
            new_n = len(layers.get((ci, cj), ()))
            for k in range(new_n, old_n):
                self.back.pop((ci, cj, k), None)
        for ci, cj in step_dirty:
            for k in range(len(layers[(ci, cj)])):
                node_s = (ci, cj, k)
                self.back[node_s] = []
                owned_back.add(node_s)

        fni, fnj = base_ways._flight_nodes_ij
        in_box = (fni >= min_i) & (fni <= max_i) & (fnj >= min_j) & (fnj <= max_j)
        dirty_f = np.zeros(len(fni), dtype=bool)
        idx_in = np.nonzero(in_box)[0]
        if len(idx_in):
            dirty_f[idx_in] = flight_dirty[fni[idx_in] - min_i, fnj[idx_in] - min_j]
        base_near_count = base_ways._near_flight_count
        base_flights = base_ways.flights[:base_near_count]
        base_long = base_ways._long_flight_records or ()
        dirty_indices = np.nonzero(dirty_f)[0].tolist()
        removed_by_step: dict[Node, set[Node]] = defaultdict(set)
        removed_pairs: set[tuple[Node, Node]] = set()
        for idx in dirty_indices:
            fn, fs = base_flights[idx]
            removed_pairs.add((fn, fs))
            if fs[:2] not in step_dirty:
                removed_by_step[fs].add(fn)
        for rec in base_long:
            fn, fs = rec[0], rec[1]
            removed_pairs.add((fn, fs))
            if fs[:2] not in step_dirty:
                removed_by_step[fs].add(fn)
        for step, drop_nodes in removed_by_step.items():
            if step in self.back:
                self.back[step] = [
                    e for e in self.back[step]
                    if not (e[0] in drop_nodes and self.kinds[e[2]][0] in ('flight', 'blocked launch'))
                ]
                owned_back.add(step)

        if src_dirty:
            self._build_roll_edges(beam_k, only_sources=src_dirty, only_targets=step_dirty)
        self._seesaw_bridges(own=owned_back)

        # Re-insert clean base flights whose landing cell was cleared by step_dirty.
        if step_dirty and base_ways._flight_steps_ij is not None and base_ways._flight_edge_ck is not None:
            fsi, fsj = base_ways._flight_steps_ij
            step_mask = np.zeros((span_i, span_j), dtype=bool)
            step_mask[
                np.fromiter((c[0] - min_i for c in step_dirty), dtype=np.int32, count=len(step_dirty)),
                np.fromiter((c[1] - min_j for c in step_dirty), dtype=np.int32, count=len(step_dirty)),
            ] = True
            clean_in = np.nonzero(
                (~dirty_f) & (fsi >= min_i) & (fsi <= max_i) & (fsj >= min_j) & (fsj <= max_j)
            )[0]
            if len(clean_in):
                landed = clean_in[step_mask[fsi[clean_in] - min_i, fsj[clean_in] - min_j]]
                if len(landed):
                    edge_ck = base_ways._flight_edge_ck
                    back_map = self.back
                    for idx in landed.tolist():
                        fn, fs = base_flights[idx]
                        if self.on_top:
                            fc_rec = base_ways._flight_records[idx]
                            if _unstable_flight_endpoint(self.on_top, fn, fs, fc_rec[3], fc_rec[5]):
                                continue
                        cost, kind = edge_ck[idx]
                        back_map[fs].append((fn, cost, kind))

        covered = {}
        for node, part in self.in_way.items():
            covered[part] = max(covered.get(part, -math.inf), self.place(node)[1])
        self.blockers = {
            part for node, part in self.on_top.items()
            if self.place(node)[1] - covered.get(part, math.inf) >= TALL_BLOCKER
        }
        self.rim = {
            r for r in base_ways.rim
            if not (min_i <= r[0] <= max_i and min_j <= r[1] <= max_j and flight_dirty[r[0] - min_i, r[1] - min_j])
        }
        if not dirty_indices:
            self.flights = list(base_flights)
        else:
            self.flights = [f for f, d in zip(base_flights, dirty_f.tolist()) if not d]
        self.flight_conditions = dict(base_ways.flight_conditions)
        self.flight_conditions_ball = dict(base_ways.flight_conditions_ball)
        if removed_pairs:
            for pair in removed_pairs:
                self.flight_conditions.pop(pair, None)
            if self.flight_conditions_ball:
                for pair in removed_pairs:
                    for b_name in BALLS:
                        self.flight_conditions_ball.pop((pair[0], pair[1], b_name), None)

        for node, step, cost, speed, raw_speed, fall, only_ball, air_frames in self._flights(
            dirty_mask=(flight_dirty, min_i, min_j)
        ):
            if self.on_top and _unstable_flight_endpoint(self.on_top, node, step, speed, fall):
                continue
            kind = self._flight_edge_kind(node, speed, fall, only_ball, air_frames)
            if fall < 1.0 and self.width.get(step) == beam_k:
                cost += RAIL_MOUNT_COST
            if step not in owned_back:
                self.back[step] = list(self.back[step])
                owned_back.add(step)
            self.back[step].append((node, cost, kind))
            self.flights.append((node, step))
            self._record_flight_condition(node, step, raw_speed, only_ball, air_frames)
        self._near_flight_count = len(self.flights)
        if not changed_cells and base_ways._long_flight_records is not None:
            long_iter = base_long
        elif base_ways._long_drop_cache is not None:
            long_iter = self._long_drop_flights_from_base(
                base_ways, changed_cells, min_i, max_i, min_j, max_j,
            )
        else:
            long_iter = self._long_drop_flights()
        for node, step, cost, speed, raw_speed, fall, only_ball, air_frames in long_iter:
            if self.on_top and _unstable_flight_endpoint(self.on_top, node, step, speed, fall):
                continue
            kind = self._flight_edge_kind(node, speed, fall, only_ball, air_frames)
            if step not in owned_back:
                self.back[step] = list(self.back[step])
                owned_back.add(step)
            self.back[step].append((node, cost, kind))
            self.flights.append((node, step))
            self._record_flight_condition(node, step, raw_speed, only_ball, air_frames)

        # 4) Incremental fan lifts (dirty radius covers extended glides and sibling fan feet).
        same_fans = (
            len(fans_list) == len(base_fan_map)
            and all(f in base_fan_map for f in fans_list)
        )
        fan_dirty_r = LIFT_MAX_REACH + math.ceil(BALL_UP / CELL) + 2
        for fan in fans_list:
            fan_recs = base_fan_map.get(fan) if same_fans else None
            if fan_recs is not None:
                fx = (fan.low[0] + fan.high[0]) / 2
                fz = (fan.low[2] + fan.high[2]) / 2
                fi, fj = math.floor(fx / CELL), math.floor(fz / CELL)
                x0 = math.floor((fan.low[0] - BALL_UP) / CELL)
                x1 = math.floor((fan.high[0] + BALL_UP) / CELL)
                z0 = math.floor((fan.low[2] - BALL_UP) / CELL)
                z1 = math.floor((fan.high[2] + BALL_UP) / CELL)
                lo_i, hi_i = min(fi - fan_dirty_r, x0) - 1, max(fi + fan_dirty_r, x1) + 1
                lo_j, hi_j = min(fj - fan_dirty_r, z0) - 1, max(fj + fan_dirty_r, z1) + 1
                fan_dirty = any(lo_i <= ci <= hi_i and lo_j <= cj <= hi_j for ci, cj in dirty_core)
                if not fan_dirty:
                    for land, foot, cost, kind, lift in fan_recs:
                        self.lifts[land].append((foot, cost, kind))
                        edge = (foot, land)
                        old_cost = self._lift_costs.get(edge)
                        if old_cost is None or cost < old_cost:
                            self.lift_conditions[edge] = lift
                            self._lift_costs[edge] = cost
                    continue
            self._lift(fan, all_fans=fans_list)
        return True

    def _build_roll_edges(
        self, beam_k: int, *,
        only_sources: set[tuple[int, int]] | None = None,
        only_targets: set[tuple[int, int]] | None = None,
    ) -> None:
        """Fast inlined neighbor + _step builder when terrain has no rail tangents."""
        ground = self.ground
        layers = ground.layers
        layers_get = layers.get
        spans_get = ground.spans.get
        back = self.back
        width_map = self.width
        in_way = self.in_way
        on_top = self.on_top
        grades_get = self.grades.get
        kind_fn = self.kind
        kinds = self.kinds
        has_grades = bool(self.grades) and self.terrain_search and not self.momentum
        has_in_way = bool(in_way)
        has_on_top = bool(on_top)

        climb_th = CLIMB
        steep_th = STEEP
        most_rise = MOST_RISE
        drop_th = DROP
        carry_max = CARRY
        fall_cost = FALL_COST
        long_fall = LONG_FALL
        long_fall_cost = LONG_FALL_COST
        steep_cost = STEEP_COST
        push_cost = PUSH_COST
        beam_cost = BEAM_COST
        min_uphill = MIN_UPHILL
        grade_align = GRADE_ALIGN
        cell_size = CELL
        ceil = math.ceil

        # Precompute 8 directions: (di, dj, step_len, ux, uz)
        dirs_info = [
            (
                di, dj,
                math.hypot(di, dj) * cell_size,
                di / math.hypot(di, dj),
                dj / math.hypot(di, dj),
            )
            for di in (-1, 0, 1) for dj in (-1, 0, 1) if di or dj
        ]
        fall_kinds = {b: kind_fn(('fall', b)) for b in FALLS}
        climb_kinds = {c: kind_fn(('climb', c)) for c in (1, 2, 3)}
        push_kinds: dict[str, int] = {}
        ride_kinds: dict[str, int] = {}
        grade_kind_cache: dict[tuple[float, int], int] = {}

        source_items = (
            ((c, layers[c]) for c in only_sources)
            if only_sources is not None
            else layers.items()
        )
        for (i, j), heights in source_items:
            for k, h in enumerate(heights):
                node = (i, j, k)
                node_grades = grades_get(node) if has_grades else None
                for di, dj, step_len, ux, uz in dirs_info:
                    n1_cell = (i + di, j + dj)
                    there1 = layers_get(n1_cell)
                    if there1:
                        if only_targets is not None and n1_cell not in only_targets:
                            continue
                        # Common fast path: adjacent cell exists (n = 1 only).
                        if len(there1) == 1:
                            hh = there1[0]
                            rise = hh - h
                            if -drop_th <= rise <= most_rise and rise <= steep_th:
                                step = (n1_cell[0], n1_cell[1], 0)
                                if rise > climb_th:
                                    cost = step_len + steep_cost * (rise - climb_th)
                                elif rise < -climb_th:
                                    fall = -rise - climb_th
                                    cell_spans = spans_get(n1_cell)
                                    if cell_spans:
                                        blocked = False
                                        for u, t in cell_spans:
                                            if u < h + 0.2 and hh + 0.5 < t:
                                                blocked = True
                                                break
                                        if blocked:
                                            continue
                                    cost = step_len + fall_cost * fall + (long_fall_cost if fall > long_fall else 0.0)
                                else:
                                    cost = step_len
                                if has_in_way and step in in_way:
                                    pk = in_way[step]
                                    ek = push_kinds.get(pk)
                                    if ek is None:
                                        ek = push_kinds[pk] = kind_fn(('push', part_kind(pk)))
                                    back[step].append((node, cost + push_cost, ek))
                                elif has_on_top and step in on_top:
                                    pk = on_top[step]
                                    ek = ride_kinds.get(pk)
                                    if ek is None:
                                        ek = ride_kinds[pk] = kind_fn(('ride', part_kind(pk)))
                                    back[step].append((node, cost, ek))
                                elif rise < -climb_th:
                                    back[step].append((node, cost, fall_kinds[_band(-rise, FALLS)]))
                                else:
                                    ek = climb_kinds[min(3, ceil(rise))] if rise > climb_th else width_map[step]
                                    if ek == beam_k:
                                        cost *= beam_cost
                                    if rise > 0.35:
                                        sw_k = width_map[step]
                                        if sw_k == beam_k and rise > 0.40 and width_map[node] != beam_k:
                                            cost += RAIL_MOUNT_COST
                                        elif (sw_k != beam_k or rise > 0.85) and _is_wall_skirt_climb(
                                            layers_get, i, j, di, dj, h, hh, step_len,
                                        ):
                                            cost += WALL_CLIMB_COST
                                    if has_grades and rise > min_uphill:
                                        best_g = 0.0
                                        if node_grades:
                                            for gx, gz, gr in node_grades:
                                                if ux * gx + uz * gz >= grade_align and gr > best_g:
                                                    best_g = gr
                                        sg = grades_get(step)
                                        if sg:
                                            for gx, gz, gr in sg:
                                                if ux * gx + uz * gz >= grade_align and gr > best_g:
                                                    best_g = gr
                                        if best_g:
                                            rg = round(best_g, 1)
                                            gk = grade_kind_cache.get((rg, ek))
                                            if gk is None:
                                                gk = grade_kind_cache[(rg, ek)] = kind_fn(('grade', rg, kinds[ek]))
                                            ek = gk
                                    back[step].append((node, cost, ek))
                            continue
                        # Multi-layer adjacent cell (n = 1).
                        level = False
                        for hh in there1:
                            if abs(hh - h) <= climb_th:
                                level = True
                                break
                        cell_spans = spans_get(n1_cell)
                        for kk, hh in enumerate(there1):
                            rise = hh - h
                            if rise > most_rise or not (-drop_th <= rise <= steep_th):
                                continue
                            fall = h - hh - climb_th
                            if fall > 0.0:
                                if level:
                                    continue
                                if cell_spans:
                                    if any(u < h + 0.2 and hh + 0.5 < t for u, t in cell_spans):
                                        continue
                                elif any(hh + 0.5 < other < h + 6.0 for other in there1):
                                    continue
                                cost = step_len + fall_cost * fall + (long_fall_cost if fall > long_fall else 0.0)
                            elif rise > climb_th:
                                cost = step_len + steep_cost * (rise - climb_th)
                            else:
                                cost = step_len
                            step = (n1_cell[0], n1_cell[1], kk)
                            back[step].append((node, *self._step(node, step, rise, cost)))
                        continue

                    # Adjacent cell empty: fall carry for n = 2..CARRY.
                    for n in range(2, carry_max + 1):
                        ncell = (i + n * di, j + n * dj)
                        there = layers_get(ncell)
                        if not there:
                            continue
                        if only_targets is not None and ncell not in only_targets:
                            break
                        level = False
                        for hh in there:
                            if abs(hh - h) <= climb_th:
                                level = True
                                break
                        if not level:
                            cell_spans = spans_get(ncell)
                            n_step_len = n * step_len
                            for kk, hh in enumerate(there):
                                rise = hh - h
                                if rise >= -climb_th or rise < -drop_th:
                                    continue
                                fall = -rise - climb_th
                                if cell_spans:
                                    if any(u < h + 0.2 and hh + 0.5 < t for u, t in cell_spans):
                                        continue
                                elif any(hh + 0.5 < other < h + 6.0 for other in there):
                                    continue
                                cost = n_step_len + fall_cost * fall + (long_fall_cost if fall > long_fall else 0.0)
                                step = (ncell[0], ncell[1], kk)
                                back[step].append((node, *self._step(node, step, rise, cost)))
                        break

    def _flight_spatial(self) -> tuple:
        """Lazily build flight bounding boxes and blocker index for fast with_parts filtering."""
        cached = self._flight_spatial_cache
        if cached is not None:
            return cached
        flights = self.flights
        n = len(flights)
        if n == 0:
            empty = np.empty(0, dtype=np.float64)
            cached = (empty, empty, empty, empty, empty, {})
            self._flight_spatial_cache = cached
            return cached
        layers = self.ground.layers
        cell = CELL
        ni = np.fromiter((f[0][0] for f in flights), dtype=np.int32, count=n)
        nj = np.fromiter((f[0][1] for f in flights), dtype=np.int32, count=n)
        si = np.fromiter((f[1][0] for f in flights), dtype=np.int32, count=n)
        sj = np.fromiter((f[1][1] for f in flights), dtype=np.int32, count=n)
        ax = (ni + 0.5) * cell
        az = (nj + 0.5) * cell
        bx = (si + 0.5) * cell
        bz = (sj + 0.5) * cell
        f_x0 = np.minimum(ax, bx)
        f_x1 = np.maximum(ax, bx)
        f_z0 = np.minimum(az, bz)
        f_z1 = np.maximum(az, bz)
        f_y = np.fromiter(
            (layers[(f[0][0], f[0][1])][f[0][2]] for f in flights),
            dtype=np.float64,
            count=n,
        )
        blocker_idx: dict[str, list[int]] = defaultdict(list)
        blockers = self.blockers
        if blockers:
            in_way_get = self.in_way.get
            on_top_get = self.on_top.get
            for idx, (node, _) in enumerate(flights):
                part = in_way_get(node) or on_top_get(node)
                if part is not None and part in blockers:
                    blocker_idx[part].append(idx)
        cached = (f_x0, f_x1, f_z0, f_z1, f_y, dict(blocker_idx))
        self._flight_spatial_cache = cached
        return cached

    def __getstate__(self) -> dict:
        state = self.__dict__.copy()
        for key in (
            '_index', '_delta', '_flight_spatial_cache',
            '_regular_cache', '_safe_single_cache',
        ):
            state[key] = None
        return state

    def __setstate__(self, state: dict) -> None:
        self.__dict__.update(state)

    def forward_tree(
        self, at: Point3, ball: str, *, flight_doubt: float = DOUBT,
    ) -> ForwardTree | None:
        """Cached single-source forward shortest-path tree on the static 0-break graph.

        Returns None when SciPy is unavailable or `(at, ball)` does not map cleanly
        to a grounded start node matching `Guide.start_from`/`Guide._from`.
        """
        if not _HAS_SCIPY:
            return None
        bidx = _BALL_TO_LEX.get(ball)
        if bidx is None:
            return None
        pos = (at[0], at[1] - BALL_UP, at[2])
        node3 = nearest(self.ground, pos, 3)
        if node3 is None or nearest(self.ground, pos, 5) != node3:
            return None
        idx = self._graph_index()
        nid = idx.node_to_id.get(node3)
        if nid is None:
            return None
        origin_sidx = nid * 3 + bidx
        cache = idx._fwd_tree_cache
        if cache is None:
            cache = {}
            idx._fwd_tree_cache = cache
        key = (len(self.kinds), flight_doubt, origin_sidx)
        tree = cache.get(key)
        if tree is not None:
            return tree
        fwd_graph, price_by_bidx = idx.ensure_fwd_graph(self, flight_doubt)
        dist_arr, pred_arr = _csgraph_dijkstra(
            fwd_graph,
            directed=True,
            indices=origin_sidx,
            return_predecessors=True,
        )
        tree = ForwardTree(self, idx, origin_sidx, dist_arr, pred_arr, price_by_bidx)
        if len(cache) >= 64:
            del cache[next(iter(cache))]
        cache[key] = tree
        return tree

    def safe_single_cells(self, margin: float) -> dict[tuple[int, int], float]:
        """Return single-layer cells whose 4 cardinal neighbors all lie within `margin`."""
        cached = getattr(self, '_safe_single_cache', None)
        if cached is not None and cached[0] == margin:
            return cached[1]
        layers = self.ground.layers
        safe_single: dict[tuple[int, int], float] = {}
        layers_get = layers.get
        for cell, hs in layers.items():
            if len(hs) != 1:
                continue
            h0 = hs[0]
            ci, cj = cell
            s1 = layers_get((ci + 1, cj))
            if not s1 or (abs(s1[0] - h0) > margin if len(s1) == 1 else all(abs(hh - h0) > margin for hh in s1)):
                continue
            s2 = layers_get((ci - 1, cj))
            if not s2 or (abs(s2[0] - h0) > margin if len(s2) == 1 else all(abs(hh - h0) > margin for hh in s2)):
                continue
            s3 = layers_get((ci, cj + 1))
            if not s3 or (abs(s3[0] - h0) > margin if len(s3) == 1 else all(abs(hh - h0) > margin for hh in s3)):
                continue
            s4 = layers_get((ci, cj - 1))
            if not s4 or (abs(s4[0] - h0) > margin if len(s4) == 1 else all(abs(hh - h0) > margin for hh in s4)):
                continue
            safe_single[cell] = h0
        self._safe_single_cache = (margin, safe_single)
        return safe_single

    def _graph_index(self) -> _WaysIndex:
        """Build and cache a dense integer-indexed view of the static Ways graph."""
        cached = self._index
        if cached is not None:
            return cached
        delta = getattr(self, '_delta', None)
        if delta is not None:
            parent, newly_dead, touched_back, fresh = delta
            parent_idx = parent._index
            if parent_idx is not None:
                cached = self._patch_graph_index(parent_idx, newly_dead, touched_back, fresh)
                self._index = cached
                return cached
        layers = self.ground.layers
        nodes_set: set[Node] = set()
        for (i, j), heights in layers.items():
            for k in range(len(heights)):
                nodes_set.add((i, j, k))
        nodes_set.update(self.back)
        nodes_set.update(self.lifts)
        nodes_set.update(self.switch)
        for source in (self.back, self.lifts):
            for edges in source.values():
                for prior, _, _ in edges:
                    nodes_set.add(prior)
        id_to_node = sorted(nodes_set)
        node_to_id = {node: nid for nid, node in enumerate(id_to_node)}
        v_count = len(id_to_node)
        switch_get = self.switch.get
        switch_bidx = [
            _BALL_TO_LEX[sw] if (sw := switch_get(node)) is not None else -1
            for node in id_to_node
        ]
        place = self.place
        places = [place(node) for node in id_to_node]
        px, py = PLACE
        floor = math.floor
        spots = [
            (floor(at[0] / px), floor(at[1] / py), floor(at[2] / px))
            for at in places
        ]
        dead = self.dead

        def pack_adj(edge_map) -> list[tuple[tuple[int, float, int, int], ...]]:
            adj: list[tuple[tuple[int, float, int, int], ...]] = [()] * v_count
            for node, edges in edge_map.items():
                if not edges:
                    continue
                packed = []
                for prior, length, kind in edges:
                    if prior not in dead:
                        pid = node_to_id[prior]
                        packed.append((pid, length, kind, switch_bidx[pid]))
                if packed:
                    adj[node_to_id[node]] = tuple(packed)
            return adj

        back_adj = pack_adj(self.back)
        has_lifts = bool(self.lifts)
        lift_adj = pack_adj(self.lifts) if has_lifts else [()] * v_count
        trap_nids = frozenset(
            node_to_id[node] for node in self.trap_switch if node in self.switch and node in node_to_id
        ) if self.trap_switch else frozenset()
        cached = _WaysIndex(
            id_to_node=id_to_node,
            node_to_id=node_to_id,
            switch_bidx=switch_bidx,
            places=places,
            spots=spots,
            back_adj=back_adj,
            lift_adj=lift_adj,
            has_lifts=has_lifts,
            trap_nids=trap_nids,
        )
        self._index = cached
        return cached

    def _patch_graph_index(
        self, parent_idx: _WaysIndex, newly_dead: set[Node], touched_back: set[Node], fresh: set[Node],
    ) -> _WaysIndex:
        """Incrementally update parent's _WaysIndex for nodes changed by with_parts."""
        old_v = len(parent_idx.id_to_node)
        p_node_to_id = parent_idx.node_to_id
        new_nodes = [n for n in sorted(fresh) if n not in p_node_to_id]
        # Also include any node present in touched_back not yet indexed (defensive).
        for n in sorted(touched_back):
            if n not in p_node_to_id and n not in fresh:
                new_nodes.append(n)
        if new_nodes:
            id_to_node = list(parent_idx.id_to_node)
            node_to_id = dict(p_node_to_id)
            switch_bidx = list(parent_idx.switch_bidx)
            places = list(parent_idx.places)
            spots = list(parent_idx.spots)
            back_adj = list(parent_idx.back_adj)
            lift_adj = list(parent_idx.lift_adj)
            px, py = PLACE
            floor = math.floor
            switch_get = self.switch.get
            place = self.place
            for node in new_nodes:
                nid = len(id_to_node)
                id_to_node.append(node)
                node_to_id[node] = nid
                sw = switch_get(node)
                switch_bidx.append(_BALL_TO_LEX[sw] if sw is not None else -1)
                at = place(node)
                places.append(at)
                spots.append((floor(at[0] / px), floor(at[1] / py), floor(at[2] / px)))
                back_adj.append(())
                lift_adj.append(())
        else:
            id_to_node = parent_idx.id_to_node
            node_to_id = p_node_to_id
            switch_bidx = parent_idx.switch_bidx
            places = parent_idx.places
            spots = parent_idx.spots
            back_adj = list(parent_idx.back_adj)
            lift_adj = parent_idx.lift_adj

        changed_back_nids: set[int] = set()
        changed_lift_nids: set[int] = set()
        for node in touched_back:
            nid = node_to_id.get(node)
            if nid is not None:
                changed_back_nids.add(nid)
        for node in new_nodes:
            changed_back_nids.add(node_to_id[node])
        if newly_dead:
            fwd = parent_idx.ensure_fwd_adj()
            for node in newly_dead:
                pid = node_to_id.get(node)
                if pid is None:
                    continue
                changed_back_nids.add(pid)
                if pid < old_v:
                    for target_nid, is_lift, _ in fwd[pid]:
                        if is_lift:
                            changed_lift_nids.add(target_nid)
                        else:
                            changed_back_nids.add(target_nid)

        dead = self.dead
        back_get = self.back.get
        for nid in changed_back_nids:
            edges = back_get(id_to_node[nid])
            if not edges:
                back_adj[nid] = ()
                continue
            packed = []
            for prior, length, kind in edges:
                if prior not in dead:
                    pid = node_to_id[prior]
                    packed.append((pid, length, kind, switch_bidx[pid]))
            back_adj[nid] = tuple(packed)

        has_lifts = parent_idx.has_lifts
        if has_lifts and changed_lift_nids:
            if lift_adj is parent_idx.lift_adj:
                lift_adj = list(lift_adj)
            lifts_get = self.lifts.get
            for nid in changed_lift_nids:
                edges = lifts_get(id_to_node[nid])
                if not edges:
                    lift_adj[nid] = ()
                    continue
                packed = []
                for prior, length, kind in edges:
                    if prior not in dead:
                        pid = node_to_id[prior]
                        packed.append((pid, length, kind, switch_bidx[pid]))
                lift_adj[nid] = tuple(packed)

        idx = _WaysIndex(
            id_to_node=id_to_node,
            node_to_id=node_to_id,
            switch_bidx=switch_bidx,
            places=places,
            spots=spots,
            back_adj=back_adj,
            lift_adj=lift_adj,
            has_lifts=has_lifts,
            trap_nids=parent_idx.trap_nids,
        )
        # Incrementally patch parent's CSR if parent already built one.
        if parent_idx._csr_cache is not None:
            idx._csr_cache = _patch_csr_for_nids(
                parent_idx._csr_cache, idx, changed_back_nids | changed_lift_nids,
            )
        # Defer forward-adjacency patching until ensure_fwd_adj() is actually needed.
        if parent_idx._fwd_cache is not None:
            idx._fwd_patch = (parent_idx, changed_back_nids, changed_lift_nids)
        return idx

    def _wide(self, node: Node) -> int:
        """The kind of a roll onto a node: by how much ground is level round it."""
        layers_get = self.ground.layers.get
        i, j, k = node
        h = self.ground.layers[(i, j)][k]
        if (i, j, h) in self.ground.rails:
            return self.kind(('roll', 'beam'))  # along a ridge: it holds only on the line
        level = 0
        for di, dj in ((-1, -1), (-1, 0), (-1, 1), (0, -1), (0, 1), (1, -1), (1, 0), (1, 1)):
            hs = layers_get((i + di, j + dj))
            if hs:
                for hh in hs:
                    if abs(hh - h) <= LEVEL:
                        level += 1
                        break
        return self.kind(('roll', 'open' if level == 8 else 'edge' if level >= 5 else 'narrow'))

    def _grades(
        self, *, only_cells: set[tuple[int, int]] | None = None,
    ) -> dict[Node, list[tuple[float, float, float]]]:
        """Sustained uphill grades at each node by direction (ux, uz, grade).

        Keeping the ascent direction prevents diagonal staircases from hiding
        a steep ramp while avoiding penalising travel perpendicular to a slope.
        """
        layers, grades = self.ground.layers, {}
        layers_get = layers.get
        directions = [
            (di, dj, di / math.hypot(di, dj), dj / math.hypot(di, dj),
             GRADE_CELLS * CELL * math.hypot(di, dj),
             MIN_GRADE * GRADE_CELLS * CELL * math.hypot(di, dj))
            for di in (-1, 0, 1) for dj in (-1, 0, 1) if di or dj
        ]
        items = ((c, layers[c]) for c in only_cells) if only_cells is not None else layers.items()
        for (i, j), heights in items:
            for di, dj, ux, uz, length, min_rise in directions:
                ends = layers_get((i + di * GRADE_CELLS, j + dj * GRADE_CELLS))
                if not ends:
                    continue
                max_end = ends[0] if len(ends) == 1 else max(ends)
                for k, h in enumerate(heights):
                    if max_end - h <= min_rise:
                        continue
                    before = h
                    for n in range(1, GRADE_CELLS + 1):
                        nearby = layers_get((i + di * n, j + dj * n))
                        if not nearby:
                            break
                        if len(nearby) == 1:
                            after = nearby[0]
                        else:
                            after = min(nearby, key=lambda height: abs(height - before))
                        if not -GRADE_DIP <= after - before <= MOST_RISE:
                            break
                        before = after
                    else:
                        grade = (before - h) / length
                        if grade > MIN_GRADE:
                            grades.setdefault((i, j, k), []).append((ux, uz, grade))
        return grades

    def _step_grade(self, prior: Node, step: Node) -> float:
        """Steepest sustained uphill grade aligned with stepping from prior to step."""
        dx, dz = step[0] - prior[0], step[1] - prior[1]
        length = math.hypot(dx, dz)
        if length <= 0.0:
            return 0.0
        ux, uz = dx / length, dz / length
        best = 0.0
        for node in (prior, step):
            for gx, gz, grade in self.grades.get(node, ()):
                if ux * gx + uz * gz >= GRADE_ALIGN and grade > best:
                    best = grade
        return best

    def _step(self, prior: Node, step: Node, rise: float, cost: float) -> tuple[float, int]:
        """The cost and the kind of a step onto a node beside, rising so."""
        if step in self.in_way:
            return cost + PUSH_COST, self.kind(('push', part_kind(self.in_way[step])))
        if step in self.on_top:
            return cost, self.kind(('ride', part_kind(self.on_top[step])))
        if rise < -CLIMB:
            return cost, self.kind(('fall', _band(-rise, FALLS)))
        kind = self.kind(('climb', min(3, math.ceil(rise)))) if rise > CLIMB else self.width[step]
        if self.kinds[kind] == ('roll', 'beam'):
            cost *= BEAM_COST  # a ball keeps on a ridge only now and then
        if rise > 0.35:
            beam_tuple = ('roll', 'beam')
            step_is_beam = self.kinds[self.width[step]] == beam_tuple
            if step_is_beam and rise > 0.40 and self.kinds[self.width[prior]] != beam_tuple:
                cost += RAIL_MOUNT_COST
            elif not step_is_beam or rise > 0.85:
                di, dj = step[0] - prior[0], step[1] - prior[1]
                if abs(di) <= 1 and abs(dj) <= 1 and (di or dj):
                    layers = self.ground.layers
                    ph = layers[prior[:2]][prior[2]]
                    sh = layers[step[:2]][step[2]]
                    if _is_wall_skirt_climb(
                        layers.get, prior[0], prior[1], di, dj, ph, sh, math.hypot(di, dj) * CELL,
                    ):
                        cost += WALL_CLIMB_COST
        if self.terrain_search and not self.momentum and rise > MIN_UPHILL:
            grade = self._step_grade(prior, step)
            if grade:
                kind = self.kind(('grade', round(grade, 1), self.kinds[kind]))
        return cost, kind

    def regular(self) -> Ways:
        """The regular guide's tighter trafo targets and local slope costs."""
        if not self.terrain_search and self.switch is self.targets:
            return self
        cached = getattr(self, '_regular_cache', None)
        if cached is not None:
            return cached
        new = copy.copy(self)
        new.kinds = list(self.kinds)
        new._kinds = dict(self._kinds)
        new._index = None
        new._delta = None
        new._flight_spatial_cache = None
        new._regular_cache = new
        new.terrain_search = False
        new.switch = self.targets
        grades = {k: self._kinds[kind[2]] for k, kind in enumerate(self.kinds) if kind[0] == 'grade'}
        new.back = defaultdict(list, self.back)
        touched_nodes: set[Node] = set()
        if grades:
            grade_nodes = self.grades
            if grade_nodes:
                grade_cells: set[tuple[int, int]] = set()
                for ci, cj, _ in grade_nodes:
                    grade_cells.add((ci, cj))
                layers_get = self.ground.layers.get
                touch_cells: set[tuple[int, int]] = set(grade_cells)
                for ci, cj in grade_cells:
                    for di in (-1, 0, 1):
                        for dj in (-1, 0, 1):
                            if di or dj:
                                nc = (ci + di, cj + dj)
                                if nc not in touch_cells and layers_get(nc):
                                    touch_cells.add(nc)
                grades_get = grades.get
                back_get = self.back.get
                for ci, cj in touch_cells:
                    hs = layers_get((ci, cj))
                    if not hs:
                        continue
                    for kk in range(len(hs)):
                        node = (ci, cj, kk)
                        edges = back_get(node)
                        if edges and any(k in grades for _, _, k in edges):
                            new.back[node] = [(p, c, grades_get(k, k)) for p, c, k in edges]
                            touched_nodes.add(node)
        parent_idx = self._index
        if parent_idx is not None:
            node_to_id = parent_idx.node_to_id
            id_to_node = parent_idx.id_to_node
            switch_bidx = list(parent_idx.switch_bidx)
            changed_sw_nids: set[int] = set()
            old_sw = self.switch
            new_sw = new.switch
            for node in old_sw.keys() | new_sw.keys():
                if old_sw.get(node) != new_sw.get(node):
                    nid = node_to_id.get(node)
                    if nid is not None:
                        sw_name = new_sw.get(node)
                        switch_bidx[nid] = _BALL_TO_LEX[sw_name] if sw_name is not None else -1
                        changed_sw_nids.add(nid)
            changed_back_nids: set[int] = set()
            changed_lift_nids: set[int] = set()
            for node in touched_nodes:
                nid = node_to_id.get(node)
                if nid is not None:
                    changed_back_nids.add(nid)
            if changed_sw_nids:
                fwd = parent_idx.ensure_fwd_adj()
                for pid in changed_sw_nids:
                    for target_nid, is_lift, _ in fwd[pid]:
                        if is_lift:
                            changed_lift_nids.add(target_nid)
                        else:
                            changed_back_nids.add(target_nid)
            back_adj = list(parent_idx.back_adj) if changed_back_nids else parent_idx.back_adj
            lift_adj = list(parent_idx.lift_adj) if changed_lift_nids else parent_idx.lift_adj
            dead = new.dead
            if changed_back_nids:
                back_get = new.back.get
                for nid in changed_back_nids:
                    edges = back_get(id_to_node[nid])
                    if not edges:
                        back_adj[nid] = ()
                        continue
                    packed = []
                    for prior, length, kind in edges:
                        if prior not in dead:
                            pid = node_to_id[prior]
                            packed.append((pid, length, kind, switch_bidx[pid]))
                    back_adj[nid] = tuple(packed)
            if parent_idx.has_lifts and changed_lift_nids:
                lifts_get = new.lifts.get
                for nid in changed_lift_nids:
                    edges = lifts_get(id_to_node[nid])
                    if not edges:
                        lift_adj[nid] = ()
                        continue
                    packed = []
                    for prior, length, kind in edges:
                        if prior not in dead:
                            pid = node_to_id[prior]
                            packed.append((pid, length, kind, switch_bidx[pid]))
                    lift_adj[nid] = tuple(packed)
            trap_nids = frozenset(
                node_to_id[node] for node in new.trap_switch
                if node in new_sw and node in node_to_id
            ) if new.trap_switch else frozenset()
            reg_idx = _WaysIndex(
                id_to_node=id_to_node,
                node_to_id=node_to_id,
                switch_bidx=switch_bidx,
                places=parent_idx.places,
                spots=parent_idx.spots,
                back_adj=back_adj,
                lift_adj=lift_adj,
                has_lifts=parent_idx.has_lifts,
                trap_nids=trap_nids,
            )
            all_changed = changed_back_nids | changed_lift_nids | changed_sw_nids
            if parent_idx._csr_cache is not None:
                reg_idx._csr_cache = (
                    parent_idx._csr_cache
                    if not all_changed
                    else _patch_csr_for_nids(parent_idx._csr_cache, reg_idx, all_changed)
                )
            if parent_idx._fwd_cache is not None:
                if changed_back_nids or changed_lift_nids:
                    reg_idx._fwd_patch = (parent_idx, changed_back_nids, changed_lift_nids)
                else:
                    reg_idx._fwd_cache = parent_idx._fwd_cache
            new._index = reg_idx
        self._regular_cache = new
        return new

    def _fit_seesaw_decks(
        self, names: set[str] | None = None,
    ) -> list[tuple[str, dict[Node, Point3], float, float, float, float, float, float, float, list[Node]]]:
        """Fit plane slope and locate high-end rim nodes for each tilted `P_Modul_30_Wippe` deck."""
        groups: dict[str, list[Node]] = defaultdict(list)
        for node, name in self.on_top.items():
            if node in self.dead or part_kind(name) != 'P_Modul_30_Wippe':
                continue
            if names is None or name in names:
                groups[name].append(node)
        fitted = []
        for name, nodes in groups.items():
            # Keep only the top deck layer per cell so underside rests do not skew tilt axis.
            by_cell: dict[tuple[int, int], tuple[float, Node]] = {}
            for n in nodes:
                h = self.place(n)[1]
                prev = by_cell.get(n[:2])
                if prev is None or h > prev[0]:
                    by_cell[n[:2]] = (h, n)
            deck = [n for _, n in by_cell.values()]
            if len(deck) < 6:
                continue
            places = {n: self.place(n) for n in deck}
            ys = [p[1] for p in places.values()]
            y_low, y_high = min(ys), max(ys)
            if y_high - y_low < 1.0:
                continue
            cx = sum(p[0] for p in places.values()) / len(places)
            cy = sum(ys) / len(ys)
            cz = sum(p[2] for p in places.values()) / len(places)
            sxx = sum((p[0] - cx) ** 2 for p in places.values())
            szz = sum((p[2] - cz) ** 2 for p in places.values())
            sxz = sum((p[0] - cx) * (p[2] - cz) for p in places.values())
            sxy = sum((p[0] - cx) * (p[1] - cy) for p in places.values())
            szy = sum((p[2] - cz) * (p[1] - cy) for p in places.values())
            det = sxx * szz - sxz * sxz
            if det <= 1e-6:
                continue
            gx = (szz * sxy - sxz * szy) / det
            gz = (sxx * szy - sxz * sxy) / det
            grad = math.hypot(gx, gz)
            if grad < 0.05:
                continue
            ax, az = gx / grad, gz / grad
            high_pts = [p for p in places.values() if p[1] >= y_high - 1.0]
            max_proj = max((p[0] - cx) * ax + (p[2] - cz) * az for p in high_pts)
            high_nodes = [
                n for n, p in places.items()
                if p[1] >= y_high - 1.2 and (p[0] - cx) * ax + (p[2] - cz) * az >= max_proj - 2.5
            ]
            if not high_nodes:
                continue
            fitted.append((name, places, y_low, cx, cz, ax, az, grad, max_proj, high_nodes))
        return fitted

    def seesaw_decks(self) -> list[tuple[str, tuple[Node, ...], tuple[float, float], float]]:
        """Public tilted seesaw metadata `(part_name, high_nodes, (ax, az), gradient)`."""
        return [
            (name, tuple(sorted(high_nodes)), (ax, az), grad)
            for name, _, _, _, _, ax, az, grad, _, high_nodes in self._fit_seesaw_decks()
        ]

    def _seesaw_bridges(
        self, names: set[str] | None = None, own: set[Node] | None = None,
    ) -> None:
        """Connect each tilted seesaw's high end one-way to the floor it tips down to."""
        fitted = self._fit_seesaw_decks(names=names)
        if not fitted:
            return
        ride_kind = self.kind(('ride', 'P_Modul_30_Wippe'))
        layers = self.ground.layers
        for name, places, y_low, cx, cz, ax, az, _, max_proj, high_nodes in fitted:
            def proj(p: Point3) -> float:
                return (p[0] - cx) * ax + (p[2] - cz) * az

            def lat(p: Point3) -> float:
                return -(p[0] - cx) * az + (p[2] - cz) * ax

            low_deck = sorted(p[1] for p in places.values() if proj(p) <= 0.0)
            ref_low = low_deck[len(low_deck) // 2] if low_deck else y_low
            tx, tz = cx + (max_proj + 3.0) * ax, cz + (max_proj + 3.0) * az
            ci, cj = math.floor(tx / CELL), math.floor(tz / CELL)
            landings: list[tuple[Node, Point3, float]] = []
            for di in range(-6, 7):
                for dj in range(-6, 7):
                    for k, h in enumerate(layers.get((ci + di, cj + dj), ())):
                        v = (ci + di, cj + dj, k)
                        if v in self.dead or self.on_top.get(v) == name:
                            continue
                        pv = (centre(ci + di), h, centre(cj + dj))
                        pr, lt = proj(pv), lat(pv)
                        if (
                            max_proj + 0.5 <= pr <= max_proj + 5.5
                            and abs(lt) <= 3.5
                            and ref_low - 3.5 <= h <= ref_low + 2.5
                        ):
                            landings.append((v, pv, lt))
            if not landings:
                continue
            for u in high_nodes:
                pu = places[u]
                lu = lat(pu)
                best: tuple[float, Node] | None = None
                for v, pv, lv in landings:
                    if abs(lv - lu) > 1.5:
                        continue
                    dist = math.hypot(pv[0] - pu[0], pv[2] - pu[2])
                    if 1.0 <= dist <= 5.5 and (best is None or dist < best[0]):
                        best = (dist, v)
                if best is None:
                    continue
                dist, v = best
                if any(prior == u and k == ride_kind for prior, _, k in self.back.get(v, ())):
                    continue
                if own is not None and v not in own:
                    own.add(v)
                    self.back[v] = list(self.back.get(v, []))
                self.back[v].append((u, dist + 2.0, ride_kind))

    def _lift_floor_bridges(
        self, names: set[str], own: set[Node],
    ) -> None:
        """Connect each raised `P_Modul_03_Floor` rim to nearby static exit roads as short flights."""
        layers = self.ground.layers
        spans = self.ground.spans
        flight_kind = self.kind(('flight', 0.45, 2))
        copied_fc = False
        for name in sorted(names):
            mod = name.split(':', 1)[0] + ':'
            floor_nodes = [
                n for n, pn in self.on_top.items() if pn == name and n not in self.dead
            ]
            if not floor_nodes:
                continue
            places = {n: (centre(n[0]), layers[n[:2]][n[2]], centre(n[1])) for n in floor_nodes}
            cx = sum(p[0] for p in places.values()) / len(places)
            cz = sum(p[2] for p in places.values()) / len(places)
            hs = sorted(p[1] for p in places.values())
            fy = hs[len(hs) // 2]
            radii = {n: math.hypot(p[0] - cx, p[2] - cz) for n, p in places.items()}
            max_r = max(radii.values())
            if max_r < 2.0:
                continue
            rim_nodes = [n for n, r in radii.items() if r >= max_r - 1.5]
            scan_r = math.ceil((max_r + 10.0) / CELL)
            ci, cj = math.floor(cx / CELL), math.floor(cz / CELL)
            exits: list[tuple[Node, Point3]] = []
            for di in range(-scan_r, scan_r + 1):
                for dj in range(-scan_r, scan_r + 1):
                    cell = (ci + di, cj + dj)
                    hs_c = layers.get(cell)
                    if not hs_c:
                        continue
                    for k, hv in enumerate(hs_c):
                        if not (fy - 3.0 <= hv <= fy + 2.8):
                            continue
                        v = (cell[0], cell[1], k)
                        if v in self.dead or (self.on_top.get(v) or '').startswith(mod):
                            continue
                        vx, vz = centre(cell[0]), centre(cell[1])
                        d_c = math.hypot(vx - cx, vz - cz)
                        if max_r - 0.5 <= d_c <= max_r + 9.5:
                            exits.append((v, (vx, hv, vz)))
            if not exits:
                continue
            for u in rim_nodes:
                ux, uy, uz = places[u]
                rx, rz = ux - cx, uz - cz
                best: tuple[float, Node] | None = None
                for v, (vx, hv, vz) in exits:
                    dx, dz = vx - ux, vz - uz
                    if dx * rx + dz * rz <= 0.0:
                        continue
                    dist = math.hypot(dx, dz)
                    if not (0.5 <= dist <= 9.5):
                        continue
                    if best is not None and dist >= best[0]:
                        continue
                    # Reject paths blocked by a tall solid wall (e.g. lift gate frame).
                    blocked = False
                    if spans and dist > 1.5:
                        steps_n = int(math.ceil(dist / CELL))
                        for s_i in range(1, steps_n):
                            frac = s_i / steps_n
                            mc = (math.floor((ux + dx * frac) / CELL), math.floor((uz + dz * frac) / CELL))
                            for su, st in spans.get(mc, ()):
                                if su < uy + 2.0 and st > max(uy, hv) + 3.2:
                                    blocked = True
                                    break
                            if blocked:
                                break
                    if not blocked:
                        best = (dist, v)
                if best is None:
                    continue
                dist, v = best
                if any(prior == u and k == flight_kind for prior, _, k in self.back.get(v, ())):
                    continue
                if v not in own:
                    own.add(v)
                    self.back[v] = list(self.back.get(v, []))
                self.back[v].append((u, dist + FLIGHT_COST, flight_kind))
                if not copied_fc:
                    self.flight_conditions = dict(self.flight_conditions)
                    copied_fc = True
                self.flight_conditions[(u, v)] = Flight(0.45, max(8.0, dist / 0.45))

    def supported_routes(self, avoid: str | None = None, *, allow_steps: bool = False) -> Ways:
        """Keep floor connections for a mechanism's return, optionally avoiding the part."""
        new = copy.copy(self)
        new.kinds = list(self.kinds)
        new._kinds = dict(self._kinds)
        new._index = None
        new._delta = None
        new._flight_spatial_cache = None
        new._regular_cache = None
        excluded_names = ('flight', 'blocked launch') if allow_steps else (
            'flight', 'blocked launch', 'ride', 'climb', 'fall'
        )
        excluded = {
            k for k, kind in enumerate(self.kinds)
            if (kind[2][0] if kind[0] == 'grade' else kind[0]) in excluded_names
        }
        blocked = {
            node for by_part in (self.in_way, self.on_top)
            for node, name in by_part.items() if name == avoid
        } if avoid is not None else set()
        if avoid is not None:
            new.omitted = self.omitted | {avoid}
        new.back = defaultdict(list, {
            node: [edge for edge in edges if edge[2] not in excluded and edge[0] not in blocked]
            for node, edges in self.back.items() if node not in blocked
        })
        new.flights = []
        return new

    def rolling_graph_arrays(self) -> RollingGraphData:
        """Return ball-partitioned forward rolling edge arrays (flights, lifts, and foreign trafos cut)."""
        idx = self._graph_index()
        v_count = len(idx.id_to_node)
        switch_bidx = idx.switch_bidx
        switch_ball: list[str | None] = [
            _BALL_LEX[sb] if sb >= 0 else None for sb in switch_bidx
        ]
        kinds = self.kinds
        kind_ok_by_bidx: tuple[list[bool], list[bool], list[bool]] = ([], [], [])
        for bidx, ball in enumerate(_BALL_LEX):
            flags = kind_ok_by_bidx[bidx]
            limit = GRADE_LIMITS[ball]
            for kt in kinds:
                head = kt[0]
                if head == 'grade':
                    if kt[1] > limit:
                        flags.append(False)
                        continue
                    inner = kt[2]
                else:
                    inner = kt
                ih = inner[0]
                if ih in ('roll', 'climb', 'fall'):
                    flags.append(True)
                elif ih in ('ride', 'push') and len(inner) >= 2:
                    flags.append(mechanism_step_penalty(ih, inner[1], ball) < 500.0)
                else:
                    flags.append(False)

        src_lists: tuple[list[int], list[int], list[int]] = ([], [], [])
        dst_lists: tuple[list[int], list[int], list[int]] = ([], [], [])
        back_adj = idx.back_adj
        for nid in range(v_count):
            steps = back_adj[nid]
            if not steps:
                continue
            nsw = switch_bidx[nid]
            for pid, _, kind, psw in steps:
                if nsw >= 0:
                    if (psw < 0 or psw == nsw) and kind_ok_by_bidx[nsw][kind]:
                        src_lists[nsw].append(pid)
                        dst_lists[nsw].append(nid)
                elif psw >= 0:
                    if kind_ok_by_bidx[psw][kind]:
                        src_lists[psw].append(pid)
                        dst_lists[psw].append(nid)
                else:
                    if kind_ok_by_bidx[0][kind]:
                        src_lists[0].append(pid)
                        dst_lists[0].append(nid)
                    if kind_ok_by_bidx[1][kind]:
                        src_lists[1].append(pid)
                        dst_lists[1].append(nid)
                    if kind_ok_by_bidx[2][kind]:
                        src_lists[2].append(pid)
                        dst_lists[2].append(nid)
        edges_by_ball = {
            ball: (
                np.asarray(src_lists[_BALL_TO_LEX[ball]], dtype=np.int32),
                np.asarray(dst_lists[_BALL_TO_LEX[ball]], dtype=np.int32),
            )
            for ball in BALLS
        }
        return RollingGraphData(
            nodes=idx.id_to_node,
            node_to_id=idx.node_to_id,
            places=idx.places,
            switch_ball=switch_ball,
            edges_by_ball=edges_by_ball,
        )

    def without_mechanisms(
        self,
        *,
        without: Collection[str] = (),
        lock: Collection[str] = (),
    ) -> Ways:
        """Return a shallow-copied counterfactual Ways with parts/trafos removed or locked.

        - `without`: removes matching parts (pushers open their road, bridges/platforms vanish,
          box fan blockers unblock lifts) and removes matching transformers (`P_Trafo_*`).
        - `lock`: freezes matching parts so `push`, `ride`, `blocked launch`, and `blocked lift`
          edges touching them cannot be traversed.
        """
        without_set = frozenset(without)
        lock_set = frozenset(lock)
        if not without_set and not lock_set:
            return self
        new = copy.copy(self)
        new.kinds = list(self.kinds)
        new._kinds = dict(self._kinds)
        new._index = None
        new._delta = None
        new._flight_spatial_cache = None
        new._regular_cache = None
        new.back = defaultdict(list, self.back)
        new.lifts = defaultdict(list, self.lifts)
        new.dead = set(self.dead)
        new.in_way = dict(self.in_way)
        new.on_top = dict(self.on_top)
        new.omitted = self.omitted | without_set | lock_set

        # 1) Counterfactual transformer removal (`without` matches P_Trafo_* names).
        if without_set and self.trafo_names:
            kept_trafos = {
                name: at for name, at in self.trafo_names.items()
                if not _matches_mechanism_spec(name, without_set)
            }
            if len(kept_trafos) != len(self.trafo_names):
                new.trafo_names = kept_trafos
                new_switch: dict[Node, str] = {}
                new_targets: dict[Node, str] = {}
                new_trap: set[Node] = set()
                new_tlist: list[tuple[float, float, float, str]] = []
                layers = self.ground.layers
                for tname, at in kept_trafos.items():
                    tkind = tname.split('_')[2]
                    new_tlist.append((at[0], at[1], at[2], tkind))
                    is_trap = _trafo_is_cliff_trap(layers, at[0], at[1], at[2], tkind)
                    for i in range(
                        math.floor((at[0] - TRAFO_REACH) / CELL),
                        math.floor((at[0] + TRAFO_REACH) / CELL) + 1,
                    ):
                        for j in range(
                            math.floor((at[2] - TRAFO_REACH) / CELL),
                            math.floor((at[2] + TRAFO_REACH) / CELL) + 1,
                        ):
                            for k, h in enumerate(layers.get((i, j), ())):
                                node_t = (i, j, k)
                                if math.dist((centre(i), h + BALL_UP, centre(j)), at) < TRAFO_REACH:
                                    new_switch[node_t] = tkind
                                    if is_trap:
                                        new_trap.add(node_t)
                                    else:
                                        new_trap.discard(node_t)
                                if abs(h - at[1]) < 4.0 and math.hypot(
                                    centre(i) - at[0], centre(j) - at[2]
                                ) < TRAFO_TARGET:
                                    new_targets[node_t] = tkind
                new.switch = new_switch
                new.targets = new_targets
                new.trap_switch = new_trap
                new.trafos = tuple(new_tlist)

        # 2) Remove `without` parts (open pushers/blockers, remove on_top decks, unblock lifts).
        removed_in_way: set[Node] = set()
        removed_on_top: set[Node] = set()
        if without_set:
            for node, pname in list(new.in_way.items()):
                if _matches_mechanism_spec(pname, without_set):
                    removed_in_way.add(node)
                    del new.in_way[node]
            for node, pname in list(new.on_top.items()):
                if _matches_mechanism_spec(pname, without_set):
                    removed_on_top.add(node)
                    del new.on_top[node]
            new.dead.update(removed_on_top)
            for node in removed_on_top:
                new.back[node] = []
            for node in removed_in_way:
                edges = self.back.get(node)
                if edges:
                    wk = self.width.get(node)
                    new.back[node] = [
                        (p, max(0.0, c - PUSH_COST), wk if wk is not None else k)
                        if self.kinds[k][0] == 'push' else (p, c, k)
                        for p, c, k in edges
                    ]
            new.blockers = {
                b for b in self.blockers if not _matches_mechanism_spec(b, without_set)
            }
            if self.lifts and any(k[0] == 'blocked lift' for k in self.kinds):
                lift_k = new.kind(('lift',))
                for land, ledges in self.lifts.items():
                    if any(self.kinds[k][0] == 'blocked lift' for _, _, k in ledges):
                        rebuilt = []
                        changed = False
                        for foot, lcost, lkind in ledges:
                            if self.kinds[lkind][0] == 'blocked lift':
                                cur_b = new.in_way.get(foot) or new.on_top.get(foot)
                                if not _is_fan_blocker(cur_b):
                                    rebuilt.append((foot, lcost, lift_k))
                                    changed = True
                                    continue
                            rebuilt.append((foot, lcost, lkind))
                        if changed:
                            new.lifts[land] = rebuilt

        # 3) Lock `lock` parts (forbid traversing push/ride/blocked launch/blocked lift on them).
        if lock_set:
            locked_in_way = {
                n for n, pname in new.in_way.items() if _matches_mechanism_spec(pname, lock_set)
            }
            locked_on_top = {
                n for n, pname in new.on_top.items() if _matches_mechanism_spec(pname, lock_set)
            }
            locked_nodes = locked_in_way | locked_on_top
            if locked_nodes:
                new.dead.update(locked_on_top)
                for node in locked_on_top:
                    new.back[node] = []
                for node in locked_in_way:
                    edges = new.back.get(node)
                    if edges:
                        new.back[node] = [
                            e for e in edges if new.kinds[e[2]][0] != 'push'
                        ]
                for node, edges in list(new.back.items()):
                    if not edges:
                        continue
                    if any(
                        p in locked_nodes
                        and new.kinds[k][0] in ('ride', 'push', 'blocked launch')
                        for p, _, k in edges
                    ):
                        new.back[node] = [
                            (p, c, k) for p, c, k in edges
                            if not (
                                p in locked_nodes
                                and new.kinds[k][0] in ('ride', 'push', 'blocked launch')
                            )
                        ]
                if new.lifts:
                    for land, ledges in list(new.lifts.items()):
                        if any(
                            foot in locked_nodes and new.kinds[k][0] == 'blocked lift'
                            for foot, _, k in ledges
                        ):
                            new.lifts[land] = [
                                (foot, lc, lk) for foot, lc, lk in ledges
                                if not (
                                    foot in locked_nodes and new.kinds[lk][0] == 'blocked lift'
                                )
                            ]
        return new

    @staticmethod
    def flight_allowed(ball: str, kind: tuple) -> bool:
        """Public predicate indicating whether `ball` may traverse edge `kind`."""
        return _flight_allowed(ball, kind)

    def with_momentum(self, *, clearance: int = 0) -> Ways | None:
        """An alternative guide that approaches steep slopes with a run-up."""
        runs = list(self._runs(clearance))
        if not runs:
            return None
        new = copy.copy(self)
        new.kinds = list(self.kinds)
        new._kinds = dict(self._kinds)
        new._index = None
        new._delta = None
        new._flight_spatial_cache = None
        new._regular_cache = None
        new.momentum = True
        new.kinds, new._kinds = list(self.kinds), dict(self._kinds)
        run = new.kind(('momentum',))
        steep = new.kind(('steep roll',))
        beams = {node for node, kind in self.width.items() if self.kinds[kind] == ('roll', 'beam')}
        new.back = defaultdict(list)
        for node, edges in self.back.items():
            if node in beams:
                continue
            h = self.place(node)[1]
            for prior, cost, kind in edges:
                if prior in beams:
                    continue
                if self.kinds[kind][0] == 'grade':
                    kind = new.kind(self.kinds[kind][2])
                if self.kinds[kind][0] == 'roll' and h - self.place(prior)[1] > STONE_GRADE:
                    kind = steep
                new.back[node].append((prior, cost, kind))
        for a, b, length in runs:
            new.back[b].append((a, length, run))
            new.back[a].append((b, length, run))
        return new

    def _runs(self, clearance: int) -> Iterator[tuple[Node, Node, float]]:
        """Straight rolls from crest to crest across supported ground."""
        for axis in (0, 1):
            strips = defaultdict(list)
            for cell, heights in self.ground.layers.items():
                if len(heights) == 1 and (*cell, 0) not in self.in_way:
                    strips[cell[1 - axis]].append((cell[axis], heights[0]))
            for across, strip in strips.items():
                strip.sort()
                for i in range(1, len(strip) - 1):
                    _, low = strip[i]
                    if not strip[i - 1][1] > low <= strip[i + 1][1]:
                        continue
                    first = last = i
                    while first > max(0, i - RUN_UP_REACH):
                        x, h = strip[first]
                        before, higher = strip[first - 1]
                        if x - before != 1 or abs(h - higher) > MOST_RISE:
                            break
                        first -= 1
                    while last < min(len(strip) - 1, i + RUN_UP_REACH):
                        x, h = strip[last]
                        after, higher = strip[last + 1]
                        if after - x != 1 or abs(h - higher) > MOST_RISE:
                            break
                        last += 1
                    if first == i or last == i:
                        continue
                    a, ha = max(strip[first:i], key=lambda point: point[1])
                    b, hb = max(strip[i + 1:last + 1], key=lambda point: point[1])
                    if min(ha, hb) - low <= RUN_UP_DROP or abs(ha - hb) >= RUN_UP_RISE:
                        continue
                    start, end = ((a, across, 0), (b, across, 0)) if axis == 0 else (
                        (across, a, 0), (across, b, 0)
                    )
                    if not clearance or self._run_has_room(start, end, axis, clearance):
                        yield start, end, (b - a) * CELL

    def _run_has_room(self, start: Node, end: Node, axis: int, clearance: int) -> bool:
        """Check the road beside a straight run through the valley."""
        layers = self.ground.layers
        across = start[1 - axis]
        for along in range(start[axis] + 1, end[axis]):
            cell = (along, across) if axis == 0 else (across, along)
            h = layers[cell][0]
            for shift in (-clearance, clearance):
                side = (along, across + shift) if axis == 0 else (across + shift, along)
                if not any(abs(h - y) < RUN_UP_LEVEL for y in layers.get(side, ())):
                    return False
        return True

    def with_parts(
        self, gone: set[str], come: list[tuple[str, np.ndarray]], *,
        cleared: set[str] | None = None,
    ) -> Ways:
        """These ways with parts elsewhere than they began: gone, the names
        of those no longer there (what was on them is on nothing, what they
        stood in the way of is open); come, name and triangles of each where
        it lies now (its faces that hold the ball are ground to ride, joined
        to the ground beside them). Flights relying on the old arrangement
        are removed."""
        new = copy.copy(self)
        new.kinds = list(self.kinds)
        new._kinds = dict(self._kinds)
        new._index = None
        new._delta = None
        new._flight_spatial_cache = None
        new._regular_cache = None
        ground = self.ground
        layers = ground.layers
        layers_copied = False
        new.ground = ground
        new.back = defaultdict(list, self.back)  # each node's list shared till it is changed
        new.in_way = {n: part for n, part in self.in_way.items() if part not in gone}
        gone_on_top: set[Node] = set()
        new_on_top: dict[Node, str] = {}
        for n, part in self.on_top.items():
            if part in gone:
                gone_on_top.add(n)
            else:
                new_on_top[n] = part
        new.on_top = new_on_top
        moved_blockers = set(cleared or ()) | {
            name for name in self.blockers & gone
            if self.terrain_search or part_kind(name) == f'{SWITCH_BRIDGE}_Bridge'
        }
        new.blockers = self.blockers - gone
        newly_dead: set[Node] = gone_on_top - self.dead
        new.dead = self.dead | newly_dead
        touched_back: set[Node] = set()
        for node in newly_dead:
            new.back[node] = []
        for node, part in self.in_way.items():
            if part in gone:
                touched_back.add(node)
                new.back[node] = [
                    (prior, cost - PUSH_COST, self.width[node])
                    if self.kinds[kind][0] == 'push' else (prior, cost, kind)
                    for prior, cost, kind in self.back.get(node, [])
                ]
        fresh: set[Node] = set()
        come_tops: list[tuple[str, list[tuple[tuple[int, int], float]]]] = []
        for name, triangles in come:
            # ground the part lies on now, or over too low for the ball, is ground no more
            part_room, part_tops = room_and_tops(triangles)
            come_tops.append((name, part_tops))
            for cell, (under, top) in part_room.items():
                for k, h in enumerate(layers.get(cell, [])):
                    if under - 0.1 < h < top - SAME:
                        node_k = (*cell, k)
                        if node_k not in new.dead:
                            newly_dead.add(node_k)
                            new.dead.add(node_k)
                        new.back[node_k] = []
        for name, part_tops in come_tops:
            for cell, h in part_tops:
                heights = layers.get(cell, [])
                if any(
                    abs(h - other) < SAME and (*cell, k) not in new.dead
                    for k, other in enumerate(heights)
                ):
                    continue
                if not layers_copied:
                    layers = dict(layers)
                    new.ground = Terrain(
                        layers, ground.rails, ground.tangents, ground.boxes, ground.marks, ground.spans,
                    )
                    layers_copied = True
                layers[cell] = heights + [h]
                new.on_top[(*cell, len(heights))] = name
                fresh.add((*cell, len(heights)))
        if fresh:
            new.width = dict(self.width)
            new._join_supports(fresh)
        else:
            new.width = self.width
        about = set(fresh)
        for i, j, _ in fresh:
            new.width[(i, j, _)] = new._wide((i, j, _))
            for di in (-1, 0, 1):
                for dj in (-1, 0, 1):
                    about.update(
                        (i + di, j + dj, k) for k in range(len(layers.get((i + di, j + dj), [])))
                    )
        own: set[Node] = set()
        for node in about - new.dead:
            h = layers[node[:2]][node[2]]
            for step, cost in neighbours(new.ground, node):
                rise = layers[step[:2]][step[2]] - h
                if step in new.dead or rise > MOST_RISE or not (node in fresh or step in fresh):
                    continue
                if step not in own:
                    own.add(step)
                    new.back[step] = list(new.back.get(step, []))
                new.back[step].append((node, *new._step(node, step, rise, cost)))
        wippe_names = {
            name for name, _ in come if part_kind(name) == 'P_Modul_30_Wippe'
        }
        if wippe_names:
            new._seesaw_bridges(names=wippe_names, own=own)
        lift_names = {
            name for name, _ in come if part_kind(name) == 'P_Modul_03_Floor'
        }
        if lift_names:
            new._lift_floor_bridges(lift_names, own)
        touched_back.update(own)
        # Incrementally maintain single-layer safety cache when ground.layers changed.
        parent_safe = getattr(self, '_safe_single_cache', None)
        if parent_safe is not None:
            if not layers_copied:
                new._safe_single_cache = parent_safe
            else:
                margin, p_safe = parent_safe
                nsafe = dict(p_safe)
                layers_get = layers.get
                dirty_safe: set[tuple[int, int]] = set()
                for fi, fj, _ in fresh:
                    for di in (-1, 0, 1):
                        for dj in (-1, 0, 1):
                            dirty_safe.add((fi + di, fj + dj))
                for cell in dirty_safe:
                    hs = layers_get(cell)
                    if not hs or len(hs) != 1:
                        nsafe.pop(cell, None)
                        continue
                    h0 = hs[0]
                    ci, cj = cell
                    s1 = layers_get((ci + 1, cj))
                    if not s1 or (abs(s1[0] - h0) > margin if len(s1) == 1 else all(abs(hh - h0) > margin for hh in s1)):
                        nsafe.pop(cell, None)
                        continue
                    s2 = layers_get((ci - 1, cj))
                    if not s2 or (abs(s2[0] - h0) > margin if len(s2) == 1 else all(abs(hh - h0) > margin for hh in s2)):
                        nsafe.pop(cell, None)
                        continue
                    s3 = layers_get((ci, cj + 1))
                    if not s3 or (abs(s3[0] - h0) > margin if len(s3) == 1 else all(abs(hh - h0) > margin for hh in s3)):
                        nsafe.pop(cell, None)
                        continue
                    s4 = layers_get((ci, cj - 1))
                    if not s4 or (abs(s4[0] - h0) > margin if len(s4) == 1 else all(abs(hh - h0) > margin for hh in s4)):
                        nsafe.pop(cell, None)
                        continue
                    nsafe[cell] = h0
                new._safe_single_cache = (margin, nsafe)
        # A blocked launch represented a crossing that required moving a part.
        # Once it moves, use the supports at its new position.
        if (fresh or moved_blockers) and self.flights:
            lain = {(i, j): layers[(i, j)][k] for i, j, k in fresh}
            stopped: dict[Node, set[Node]] = defaultdict(set)
            f_x0, f_x1, f_z0, f_z1, f_y, blocker_idx = self._flight_spatial()
            flights = self.flights
            if moved_blockers:
                for part in moved_blockers:
                    for idx in blocker_idx.get(part, ()):
                        node, step = flights[idx]
                        stopped[step].add(node)
            if lain:
                xs = [c[0] for c in lain]
                zs = [c[1] for c in lain]
                ys = list(lain.values())
                lx0, lx1 = min(xs) * CELL, (max(xs) + 1) * CELL
                lz0, lz1 = min(zs) * CELL, (max(zs) + 1) * CELL
                ly_min, ly_max = min(ys), max(ys)
                cand = np.nonzero(
                    (f_x1 >= lx0) & (f_x0 <= lx1)
                    & (f_z1 >= lz0) & (f_z0 <= lz1)
                    & (f_y < ly_max - 0.5) & (f_y > ly_min - OVERHEAD)
                )[0]
                place = self.place
                lain_get = lain.get
                floor = math.floor
                dist = math.dist
                half_cell = CELL / 2
                for idx in cand.tolist():
                    node, step = flights[idx]
                    if node in stopped.get(step, ()):
                        continue
                    a, b = place(node), place(step)
                    n = max(2, int(dist((a[0], a[2]), (b[0], b[2])) / half_cell))
                    ay = a[1]
                    ay_lo = ay + 0.5
                    ay_hi = ay + OVERHEAD
                    ax, az = a[0], a[2]
                    dx_f, dz_f = (b[0] - ax) / n, (b[2] - az) / n
                    for t in range(1, n):
                        h = lain_get((floor((ax + dx_f * t) / CELL), floor((az + dz_f * t) / CELL)))
                        if h is not None and ay_lo < h < ay_hi:
                            stopped[step].add(node)
                            break
            if stopped:
                touched_back.update(stopped)
                for step, nodes in stopped.items():
                    new.back[step] = [
                        s for s in new.back.get(step, [])
                        if not (s[0] in nodes and new.kinds[s[2]][0] in ('flight', 'blocked launch'))
                    ]
                new.flights = [f for f in flights if f[0] not in stopped.get(f[1], ())]
        lifts_changed = False
        if self.lifts and gone and any(k[0] == 'blocked lift' for k in self.kinds):
            lift_k = new.kind(('lift',))
            updated_lifts: defaultdict[Node, list[tuple[Node, float, int]]] | None = None
            for land, edges in self.lifts.items():
                if not any(self.kinds[k][0] == 'blocked lift' for _, _, k in edges):
                    continue
                rebuilt = []
                changed_here = False
                for foot, lcost, lkind in edges:
                    if self.kinds[lkind][0] == 'blocked lift':
                        cur_blocker = new.in_way.get(foot) or new.on_top.get(foot)
                        if not _is_fan_blocker(cur_blocker):
                            rebuilt.append((foot, lcost, lift_k))
                            changed_here = True
                            continue
                    rebuilt.append((foot, lcost, lkind))
                if changed_here:
                    if updated_lifts is None:
                        updated_lifts = defaultdict(list, self.lifts)
                    updated_lifts[land] = rebuilt
            if updated_lifts is not None:
                new.lifts = updated_lifts
                lifts_changed = True
        newly_dead = new.dead - self.dead
        touched_back.update(newly_dead)
        if self._index is not None and not lifts_changed:
            new._delta = (self, newly_dead, touched_back, fresh)
        new.fresh = fresh
        return new

    def _join_supports(self, fresh: set[Node]) -> None:
        """Fill rolling seams with an end on the newly positioned support."""
        layers = self.ground.layers
        near = {
            (i + di, j + dj)
            for i, j, _ in fresh
            for di in range(-SEAM - 1, SEAM + 2)
            for dj in range(-SEAM - 1, SEAM + 2)
            if (i + di, j + dj) in layers
        }
        live = {
            cell: [h for k, h in enumerate(layers[cell])
                   if (*cell, k) not in self.dead and (*cell, k) not in self.in_way]
            for cell in near
        }
        starts = [((i, j), layers[(i, j)][k]) for i, j, k in sorted(fresh)]
        for cell, added in _bridge_seams(live, starts).items():
            for h in sorted(added):
                heights = layers.get(cell, [])
                if any(abs(h - old) < MERGE for old in heights):
                    continue
                layers[cell] = heights + [h]
                fresh.add((*cell, len(heights)))

    def unknown(self, a: Point3, b: Point3) -> int:
        """The kind of a break crossed somehow from a to b: by the part that
        moves nearest it, if one is near."""
        mid = tuple((a[k] + b[k]) / 2 for k in range(3))
        near = min(self.loose, key=lambda part: math.dist(part[1], mid), default=None)
        by = near[0] if near and math.dist(near[1], mid) < BY_PART + math.dist(a, b) / 2 else ''
        return self.kind(('unknown', by))

    def kind(self, kind: tuple) -> int:
        """The number a kind of step goes by here."""
        if kind not in self._kinds:
            self._kinds[kind] = len(self.kinds)
            self.kinds.append(kind)
        return self._kinds[kind]

    def sector_transitions(
        self,
        start_at: Point3,
        goal_at: Point3,
        active_exits: Sequence[str],
        *,
        switch_balls: frozenset[str],
        downstream_breaks: dict[str, int],
        use_join: bool = True,
        inf_breaks: int = 1 << 20,
    ) -> dict[tuple[str, str], tuple[int, float]]:
        """Evaluate `(unknown_breaks, cost)` for `(entry_ball, exit_ball)` across one sector.

        Uses one batched predecessor-free SciPy Dijkstra for exact 0-break costs and cached
        C-level forward BFS to decide 1-break `_join()` reachability without re-settling or
        splicing the CSR per pair. Falls back to exact `Guide` on small/non-SciPy terrains
        or boundary edge cases (foreign switch start, dead start, snapped node mismatch).
        """
        unreach: tuple[int, float] = (inf_breaks, math.inf)
        sec_trans: dict[tuple[str, str], tuple[int, float]] = {
            (eb, xb): unreach for eb in BALLS for xb in BALLS
        }
        if not active_exits:
            return sec_trans

        def exact_join(entry_ball: str, exit_ball: str) -> tuple[int, float]:
            joined = Guide(self, goal_at, goal_balls=frozenset({exit_ball}))
            joined.start_from(start_at, entry_ball)
            return joined.break_count(start_at, entry_ball, exact=True)

        idx = self._graph_index()
        v_count = len(idx.id_to_node)
        if not (_HAS_SCIPY and v_count >= 256):
            best_brk: dict[str, int] = {b: inf_breaks for b in BALLS}
            pending: list[tuple[str, str]] = []
            for exit_ball in active_exits:
                base_guide = Guide(self, goal_at, goal_balls=frozenset({exit_ball}))
                d_brk = downstream_breaks[exit_ball]
                for entry_ball in BALLS:
                    if entry_ball != exit_ball and exit_ball not in switch_balls:
                        continue
                    brk, rem = base_guide.break_count(start_at, entry_ball, exact=True)
                    if brk < inf_breaks and rem < NOWHERE:
                        sec_trans[(entry_ball, exit_ball)] = (brk, rem)
                        tot_b = brk + d_brk
                        if tot_b < best_brk[entry_ball]:
                            best_brk[entry_ball] = tot_b
                    elif use_join:
                        pending.append((entry_ball, exit_ball))
            pending.sort(key=lambda pair: (downstream_breaks[pair[1]], pair[0] != pair[1]))
            for entry_ball, exit_ball in pending:
                d_brk = downstream_breaks[exit_ball]
                if d_brk >= inf_breaks or 1 + d_brk > best_brk[entry_ball]:
                    continue
                val = exact_join(entry_ball, exit_ball)
                sec_trans[(entry_ball, exit_ball)] = val
                if val[0] < inf_breaks and val[0] + d_brk < best_brk[entry_ball]:
                    best_brk[entry_ball] = val[0] + d_brk
            return sec_trans

        goal_node = nearest(self.ground, goal_at, 30)
        foot_pt: Point3 = (start_at[0], start_at[1] - BALL_UP, start_at[2])
        sn = nearest(self.ground, foot_pt, 3)
        if goal_node is None or sn is None:
            return sec_trans
        node_to_id = idx.node_to_id
        goal_id = node_to_id.get(goal_node)
        sn_id = node_to_id.get(sn)
        if goal_id is None or sn_id is None:
            return sec_trans

        goal_sw = idx.switch_bidx[goal_id]
        exit_order: list[str] = []
        goal_sidxs: list[int] = []
        for exit_ball in active_exits:
            xb = _BALL_TO_LEX[exit_ball]
            if goal_sw < 0 or goal_sw == xb:
                exit_order.append(exit_ball)
                goal_sidxs.append(goal_id * 3 + xb)
        if not goal_sidxs:
            return sec_trans

        graph, _ = idx.ensure_default_dp_graph(self)
        dist_mat = _csgraph_dijkstra(
            graph,
            directed=True,
            indices=goal_sidxs,
            return_predecessors=False,
        )
        if dist_mat.ndim == 1:
            dist_mat = dist_mat[None, :]

        best_brk = {b: inf_breaks for b in BALLS}
        pending = []
        exit_row: dict[str, int] = {}
        for row_i, exit_ball in enumerate(exit_order):
            exit_row[exit_ball] = row_i
            dist_row = dist_mat[row_i]
            d_brk = downstream_breaks[exit_ball]
            for entry_ball in BALLS:
                if entry_ball != exit_ball and exit_ball not in switch_balls:
                    continue
                rem = float(dist_row[sn_id * 3 + _BALL_TO_LEX[entry_ball]])
                if math.isfinite(rem) and rem < NOWHERE:
                    sec_trans[(entry_ball, exit_ball)] = (0, rem)
                    if d_brk < best_brk[entry_ball]:
                        best_brk[entry_ball] = d_brk
                elif use_join:
                    pending.append((entry_ball, exit_ball))

        if not pending:
            return sec_trans

        pending.sort(key=lambda pair: (downstream_breaks[pair[1]], pair[0] != pair[1]))
        origin_node = nearest(self.ground, foot_pt, 5)
        sn_ok_common = origin_node == sn and sn not in self.dead
        sw_sn = idx.switch_bidx[sn_id]
        is_rim_np: np.ndarray | None = None
        fwd_fin = None
        near_balls_cache: dict[str, tuple[bool, bool, bool]] = {}
        goal_rim_cache: dict[str, tuple[tuple[bool, bool, bool], tuple[float, float, float]]] = {}
        gap_cost = (
            UNKNOWN_COST[0]
            + UNKNOWN_COST[1] * math.dist(start_at, goal_at)
            + UNKNOWN_COST[2] * max(0.0, goal_at[1] - start_at[1])
        )
        for entry_ball, exit_ball in pending:
            d_brk = downstream_breaks[exit_ball]
            if d_brk >= inf_breaks or 1 + d_brk > best_brk[entry_ball]:
                continue
            eb_idx = _BALL_TO_LEX[entry_ball]
            if not sn_ok_common or (sw_sn >= 0 and sw_sn != eb_idx):
                val = exact_join(entry_ball, exit_ball)
                sec_trans[(entry_ball, exit_ball)] = val
                if val[0] < inf_breaks and val[0] + d_brk < best_brk[entry_ball]:
                    best_brk[entry_ball] = val[0] + d_brk
                continue
            near_b = near_balls_cache.get(entry_ball)
            if near_b is None:
                if fwd_fin is None:
                    fwd_fin = idx.ensure_fwd_fin_csr(self)
                reached = _csgraph_bfs(
                    fwd_fin,
                    sn_id * 3 + eb_idx,
                    directed=True,
                    return_predecessors=False,
                )
                rem_mod = reached % 3
                near_b = (
                    bool(np.any(rem_mod == 0)),
                    bool(np.any(rem_mod == 1)),
                    bool(np.any(rem_mod == 2)),
                )
                near_balls_cache[entry_ball] = near_b
            ginfo = goal_rim_cache.get(exit_ball)
            if ginfo is None:
                if is_rim_np is None:
                    is_rim_np = idx.ensure_is_rim(self.rim)
                d2 = dist_mat[exit_row[exit_ball]].reshape(v_count, 3)
                fin2 = np.isfinite(d2)
                m0 = fin2[:, 0] & is_rim_np
                m1 = fin2[:, 1] & is_rim_np
                m2 = fin2[:, 2] & is_rim_np
                h0, h1, h2 = bool(np.any(m0)), bool(np.any(m1)), bool(np.any(m2))
                ginfo = (
                    (h0, h1, h2),
                    (
                        float(d2[m0, 0].min()) if h0 else math.inf,
                        float(d2[m1, 1].min()) if h1 else math.inf,
                        float(d2[m2, 2].min()) if h2 else math.inf,
                    ),
                )
                goal_rim_cache[exit_ball] = ginfo
            g_has, g_min = ginfo
            shared_min = min(
                (g_min[b] for b in range(3) if near_b[b] and g_has[b]),
                default=math.inf,
            )
            if not math.isfinite(shared_min):
                sec_trans[(entry_ball, exit_ball)] = unreach
                continue
            est = gap_cost + shared_min
            if est >= NOWHERE * 0.5:
                val = exact_join(entry_ball, exit_ball)
            else:
                val = (1, est)
            sec_trans[(entry_ball, exit_ball)] = val
            if val[0] < inf_breaks and val[0] + d_brk < best_brk[entry_ball]:
                best_brk[entry_ball] = val[0] + d_brk
        return sec_trans

    def place(self, node: Node) -> Point3:
        i, j, k = node
        return ((i + 0.5) * CELL, self.ground.layers[(i, j)][k], (j + 0.5) * CELL)

    def _flights_from_base(self, base_ways: Ways):
        """Reuse base_ways flights outside the 38-cell neighborhood of changed terrain cells."""
        layers = self.ground.layers
        spans = self.ground.spans
        base_layers = base_ways.ground.layers
        base_spans = base_ways.ground.spans
        if not layers:
            return
        changed: list[tuple[int, int]] = []
        for c, hs in layers.items():
            if base_layers.get(c) != hs or base_spans.get(c) != spans.get(c):
                changed.append(c)
        for c in base_layers:
            if c not in layers:
                changed.append(c)
        if not changed:
            self.rim.update(base_ways.rim)
            yield from base_ways._flight_records
            return
        all_cells = layers.keys()
        min_i = min(c[0] for c in all_cells)
        max_i = max(c[0] for c in all_cells)
        min_j = min(c[1] for c in all_cells)
        max_j = max(c[1] for c in all_cells)
        for c in changed:
            if c[0] < min_i:
                min_i = c[0]
            if c[0] > max_i:
                max_i = c[0]
            if c[1] < min_j:
                min_j = c[1]
            if c[1] > max_j:
                max_j = c[1]
        span_i = max_i - min_i + 1
        span_j = max_j - min_j + 1
        if span_i * span_j > 20_000_000:
            yield from self._flights()
            return
        # Exact Chebyshev dilation by pad = max(FLIGHT, RUN_UP) + 2 via two 1D sliding sums.
        pad = max(FLIGHT, RUN_UP) + 2
        mark = np.zeros((span_i, span_j), dtype=np.int32)
        ci = np.array([c[0] - min_i for c in changed], dtype=np.int32)
        cj = np.array([c[1] - min_j for c in changed], dtype=np.int32)
        mark[ci, cj] = 1
        # Dilate along axis 0
        cs0 = np.zeros((span_i + 1, span_j), dtype=np.int32)
        np.cumsum(mark, axis=0, out=cs0[1:])
        lo0 = np.maximum(0, np.arange(span_i) - pad)
        hi0 = np.minimum(span_i, np.arange(span_i) + pad + 1)
        dil0 = (cs0[hi0] - cs0[lo0] > 0).astype(np.int32)
        # Dilate along axis 1
        cs1 = np.zeros((span_i, span_j + 1), dtype=np.int32)
        np.cumsum(dil0, axis=1, out=cs1[:, 1:])
        lo1 = np.maximum(0, np.arange(span_j) - pad)
        hi1 = np.minimum(span_j, np.arange(span_j) + pad + 1)
        dirty = (cs1[:, hi1] - cs1[:, lo1]) > 0
        # Reuse rim nodes and flights from clean launch nodes.
        for rnode in base_ways.rim:
            ri, rj = rnode[0] - min_i, rnode[1] - min_j
            if 0 <= ri < span_i and 0 <= rj < span_j and not dirty[ri, rj]:
                self.rim.add(rnode)
        for rec in base_ways._flight_records:
            node = rec[0]
            ri, rj = node[0] - min_i, node[1] - min_j
            if 0 <= ri < span_i and 0 <= rj < span_j and not dirty[ri, rj]:
                yield rec
        yield from self._flights(dirty_mask=(dirty, min_i, min_j))

    def _flights(self, *, dirty_mask: tuple[np.ndarray, int, int] | None = None):
        """From each node at an edge, in RAYS directions, the first two
        places a ball flying off it could come down: as far off as its speed
        takes it while it falls that deep, at a cost for the speed needed."""
        layers = self.ground.layers
        pad = max(FLIGHT, RUN_UP) + 2
        if dirty_mask is not None:
            dgrid, dmin_i, dmin_j = dirty_mask
            di_nz, dj_nz = np.nonzero(dgrid)
            if len(di_nz) == 0:
                return
            roi_i0 = dmin_i + int(di_nz.min()) - pad
            roi_i1 = dmin_i + int(di_nz.max()) + pad
            roi_j0 = dmin_j + int(dj_nz.min()) - pad
            roi_j1 = dmin_j + int(dj_nz.max()) + pad
            cells = sorted(
                c for c in layers if roi_i0 <= c[0] <= roi_i1 and roi_j0 <= c[1] <= roi_j1
            )
        else:
            cells = sorted(layers)
        if not cells:
            return
        deep = max(len(layers[c]) for c in cells)
        table = np.full((len(cells) + 1, deep), np.nan)  # the last row: no cell
        for n, c in enumerate(cells):
            table[n, : len(layers[c])] = layers[c]
        ci = np.array([c[0] for c in cells], dtype=np.int64)
        cj = np.array([c[1] for c in cells], dtype=np.int64)
        low_i, low_j = int(ci.min()) - pad, int(cj.min()) - pad
        hi_i, hi_j = int(ci.max()) + pad, int(cj.max()) + pad
        span_i, span_j = hi_i - low_i + 1, hi_j - low_j + 1
        use_grid = span_i * span_j <= 20_000_000
        if use_grid:
            grid = np.full((span_i, span_j), len(cells), dtype=np.int32)
            grid[ci - low_i, cj - low_j] = np.arange(len(cells), dtype=np.int32)

            def rows(qi, qj):
                return grid[qi - low_i, qj - low_j]
        else:
            span = hi_j - low_j + 1
            keys = (ci - low_i) * span + (cj - low_j)  # sorted, as cells are

            def rows(qi, qj):
                key = (qi - low_i) * span + (qj - low_j)
                at = np.minimum(np.searchsorted(keys, key), len(keys) - 1)
                return np.where(keys[at] == key, at, len(cells))

        spans = self.ground.spans
        if spans:
            if dirty_mask is not None:
                scells = sorted(
                    c for c in spans if roi_i0 <= c[0] <= roi_i1 and roi_j0 <= c[1] <= roi_j1
                )
            else:
                scells = sorted(spans)
            if not scells:
                spans = {}
        if spans:
            sdeep = max(len(spans[c]) for c in scells)
            su_table = np.full((len(scells) + 1, sdeep), np.nan)
            st_table = np.full((len(scells) + 1, sdeep), np.nan)
            for n, c in enumerate(scells):
                for m, (u, t) in enumerate(spans[c]):
                    su_table[n, m] = u
                    st_table[n, m] = t
            sci = np.array([c[0] for c in scells], dtype=np.int64)
            scj = np.array([c[1] for c in scells], dtype=np.int64)
            if use_grid:
                in_q = (sci >= low_i) & (sci <= hi_i) & (scj >= low_j) & (scj <= hi_j)
                sgrid = np.full((span_i, span_j), len(scells), dtype=np.int32)
                sgrid[sci[in_q] - low_i, scj[in_q] - low_j] = np.nonzero(in_q)[0].astype(np.int32)

                def srows(qi, qj):
                    return sgrid[qi - low_i, qj - low_j]
            else:
                slow_i, slow_j = int(sci.min()) - pad, int(scj.min()) - pad
                sspan = int(scj.max()) - slow_j + pad + 1
                skeys = (sci - slow_i) * sspan + (scj - slow_j)

                def srows(qi, qj):
                    key = (qi - slow_i) * sspan + (qj - slow_j)
                    at = np.minimum(np.searchsorted(skeys, key), len(skeys) - 1)
                    return np.where(skeys[at] == key, at, len(scells))

        ni = np.repeat(np.arange(len(cells)), [len(layers[c]) for c in cells])
        nk = np.concatenate([np.arange(len(layers[c])) for c in cells])
        i, j, h = ci[ni], cj[ni], table[ni, nk]
        if dirty_mask is not None:
            dgrid, dmin_i, dmin_j = dirty_mask
            in_d = (
                (i >= dmin_i) & (i < dmin_i + dgrid.shape[0])
                & (j >= dmin_j) & (j < dmin_j + dgrid.shape[1])
            )
            keep = np.zeros(len(i), dtype=bool)
            if in_d.any():
                keep[in_d] = dgrid[i[in_d] - dmin_i, j[in_d] - dmin_j]
            if not keep.any():
                return
            i, j, nk, h = i[keep], j[keep], nk[keep], h[keep]
        angles = np.arange(RAYS) * (2 * math.pi / RAYS)
        dx, dz = np.cos(angles), np.sin(angles)
        x, z = (i + 0.5) * CELL, (j + 0.5) * CELL
        with np.errstate(invalid='ignore'):
            # an edge: a direction with no ground going on, a cell and a half that way
            bi = np.floor((x[:, None] + 1.5 * dx[None, :]) / CELL).astype(np.int64)
            bj = np.floor((z[:, None] + 1.5 * dz[None, :]) / CELL).astype(np.int64)
            beside = table[rows(bi, bj)]  # node, ray, layer
            open_ = ~(np.abs(beside - h[:, None, None]) <= LEVEL).any(axis=2)
            rim = np.nonzero(open_.any(axis=1))[0]
            self.rim.update(zip(i[rim].tolist(), j[rim].tolist(), nk[rim].tolist()))
            open_n, open_r = np.nonzero(open_)
            reach = np.arange(1, FLIGHT + 1, dtype=np.float64)
            back = np.arange(1, RUN_UP + 1, dtype=np.float64)
            n_cells_val = len(cells)
            for first in range(0, len(open_n), 32000):
                pn = open_n[first : first + 32000]
                pr = open_r[first : first + 32000]
                px, pz = x[pn], z[pn]
                pdx, pdz = dx[pr], dz[pr]
                # Forward reach lookup first: skip rays with zero ground cells within reach=2..FLIGHT.
                ti = np.floor((px[:, None] + pdx[:, None] * reach[None, :]) / CELL).astype(np.int32)
                tj = np.floor((pz[:, None] + pdz[:, None] * reach[None, :]) / CELL).astype(np.int32)
                row = rows(ti, tj)  # pair, reach
                has_land = (row[:, 1:] < n_cells_val).any(axis=1)
                if not has_land.any():
                    continue
                if not has_land.all():
                    pn = pn[has_land]
                    pr = pr[has_land]
                    px = px[has_land]
                    pz = pz[has_land]
                    pdx = pdx[has_land]
                    pdz = pdz[has_land]
                    ti = ti[has_land]
                    tj = tj[has_land]
                    row = row[has_land]
                b_len = len(pn)
                b_idx = np.arange(b_len)
                ph = h[pn]
                # behind the edge, follow continuous ground to detect upward launch lips and
                # downhill run-ups (including dips before a kicker lip, as on jump ramps)
                bi = np.floor((px[:, None] - pdx[:, None] * back[None, :]) / CELL).astype(np.int32)
                bj = np.floor((pz[:, None] - pdz[:, None] * back[None, :]) / CELL).astype(np.int32)
                back_h = table[rows(bi, bj)]  # pair, back, layer
                prev = ph.copy()
                alive = np.ones(b_len, bool)
                max_drop = np.zeros(b_len)
                run_cells = np.zeros(b_len, dtype=np.int32)
                min_back = ph.copy()
                opp_rise = np.zeros(b_len)
                lip_rising = np.ones(b_len, bool)
                lip_slopes = []
                for k in range(RUN_UP):
                    cand = back_h[:, k, :]
                    diff = np.abs(cand - prev[:, None])
                    step_ok = diff <= MOST_RISE
                    pick = np.where(step_ok, diff, np.inf).argmin(axis=1)
                    picked = cand[b_idx, pick]
                    ok = alive & step_ok.any(axis=1)
                    run_cells = np.where(ok, k + 1, run_cells)
                    if k < LAUNCH_SLOPE_CELLS:
                        # Require every consecutive step behind the rim to genuinely rise so
                        # narrow curbs/railings beside flat floors are never treated as ramps.
                        lip_rising &= ok & ((prev - picked) > 0.05 * CELL)
                        slope_k = np.where(ok, (ph - picked) / ((k + 1) * CELL), 0.0)
                        lip_slopes.append(np.maximum(0.0, slope_k))
                    if k < 10:
                        min_back = np.where(ok & (picked < min_back), picked, min_back)
                        opp_rise = np.where(ok, np.maximum(opp_rise, picked - min_back), opp_rise)
                    alive = ok
                    prev = np.where(ok, picked, prev)
                    rise_k = picked - ph
                    max_drop = np.where(ok & (rise_k > max_drop), rise_k, max_drop)
                trough_wall = (
                    (~lip_rising)
                    & ((ph - min_back) >= 0.35)
                    & (opp_rise >= 0.25)
                    & (max_drop < 0.5)
                )
                lip_slope = np.where(
                    lip_rising,
                    np.minimum(
                        MAX_LAUNCH_SLOPE,
                        np.minimum.reduce(lip_slopes) if lip_slopes else np.zeros(b_len),
                    ),
                    0.0,
                )
                lip_slope = np.where(lip_slope > 0.05, lip_slope, 0.0)
                slope_sec = np.hypot(1.0, lip_slope)
                given = 2.0 * GRAVITY * ROLLING * max_drop

                there = table[row]  # pair, reach, layer
                fall = ph[:, None, None] - there
                arc_lift = lip_slope[:, None] * reach[None, :] * CELL
                fall_eff = fall + arc_lift[:, :, None]
                time_arr = np.sqrt(2.0 * (np.maximum(fall_eff, 0.0) + SAG) / GRAVITY)
                speed = (reach[None, :, None] / time_arr) * slope_sec[:, None, None]
                # ground in its way: the ball follows a parabola with initial slope lip_slope;
                # standable floors above the curve (reach >= 2) or solid walls/arches (> 1.8
                # above the flight envelope at reach >= 1) stop it
                over = np.where(fall > -OVERHEAD, -fall, -np.inf).max(axis=2)
                over_eff = over - arc_lift
                room_arr = np.where(over_eff > CLEAR, -np.inf, (CLEAR - over_eff) / reach**2)
                # Do not let a low curb or lip at reach == 1 kill flat/ramp launches; only solid
                # walls well above the launch envelope block at reach == 1.
                room_arr[:, 0] = np.where(over_eff[:, 0] > 1.8, -np.inf, np.inf)
                wall_clear = True
                if spans:
                    srow = srows(ti, tj)
                    s_under = su_table[srow]
                    s_top = st_table[srow]
                    blocks = s_under < (ph[:, None, None] + arc_lift[:, :, None] + CLEAR)
                    wall = np.where(blocks, s_top - ph[:, None, None], -np.inf).max(axis=2)
                    wall_eff = wall - arc_lift
                    room_arr[:, 0] = np.where(wall_eff[:, 0] > 1.8, -np.inf, room_arr[:, 0])
                    room_arr[:, 1:] = np.where(wall_eff[:, 1:] > 0.7, -np.inf, room_arr[:, 1:])
                    wall_clear = wall_eff[:, :, None] <= 1.8
                room_arr = np.minimum.accumulate(room_arr, axis=1)
                deepest = np.full(room_arr.shape, np.inf)
                deepest[:, 1:] = room_arr[:, :-1] * reach[1:] ** 2
                clear = (fall_eff <= deepest[:, :, None]) & wall_clear
                lands = (
                    (reach[None, :, None] >= 2)
                    & (fall_eff > -0.5) & (speed <= FASTEST + RUN_DOWN) & clear
                    & ~(trough_wall[:, None, None] & (fall >= 10.0))
                    & ~((lip_slope[:, None, None] == 0.0) & (over[:, 0:1, None] >= 0.30) & (fall >= 10.0))
                )
                # in a cell, the highest it can come down on; along a ray, the first two
                # cells plus up to two deeper lower-deck bands separated by DROP_BAND_STEP
                top = np.where(lands, there, -np.inf).max(axis=2)
                layer = np.where(lands, there, -np.inf).argmax(axis=2)
                any_ = np.isfinite(top)
                deep_ref = np.full(b_len, -np.inf, dtype=np.float64)
                for pass_i in range(4):
                    if pass_i < 2:
                        mask = any_
                    else:
                        mask = any_ & ((ph[:, None] - top) >= (deep_ref[:, None] + DROP_BAND_STEP))
                    hit = mask.argmax(axis=1)
                    a = np.nonzero(mask.any(axis=1))[0]
                    if len(a) == 0:
                        if pass_i >= 2:
                            break
                        continue
                    c = hit[a]
                    f = ph[a] - top[a, c]
                    deep_ref[a] = np.maximum(deep_ref[a], f)
                    rc = reach[c]
                    lsl = lip_slope[a]
                    al_arr = lsl * rc * CELL
                    fe = f + al_arr
                    raw_v = (
                        rc / np.sqrt(2.0 * (np.maximum(fe, 0.0) + SAG) / GRAVITY)
                    ) * np.hypot(1.0, lsl)
                    v = np.sqrt(np.maximum(raw_v * raw_v - given[a], 0.0))  # ball must add
                    band_pen = DEEP_BAND_COST if pass_i >= 2 else 0.0
                    short_run = (
                        (run_cells[a] <= 5)
                        & (max_drop[a] < 0.5)
                        & (v >= 0.42)
                    )
                    fast_deep = (
                        (lsl == 0.0)
                        & (v >= 0.48)
                        & (f >= 10.0)
                        & (rc >= 18)
                    )
                    cost = (
                        rc * CELL + FLIGHT_COST + band_pen
                        + np.where(short_run, SHORT_RUN_COST, 0.0)
                        + np.where(fast_deep, FAST_DEEP_FLIGHT_COST, 0.0)
                        + SPEED_COST * np.maximum(0.0, v - EASY)
                    )
                    r = row[a, c]
                    na = pn[a]
                    ni_l = i[na].tolist()
                    nj_l = j[na].tolist()
                    nk_l = nk[na].tolist()
                    ti_l = ci[r].tolist()
                    tj_l = cj[r].tolist()
                    kk_l = layer[a, c].tolist()
                    ff_arr = np.maximum(0.0, f)
                    ff_l = ff_arr.tolist()
                    for ni_v, nj_v, nk_v, ti_v, tj_v, kk_v, cc_v, vv_v, rv_v, ff_v in zip(
                        ni_l, nj_l, nk_l, ti_l, tj_l, kk_l,
                        cost.tolist(), v.tolist(), raw_v.tolist(), ff_l,
                    ):
                        yield (
                            (ni_v, nj_v, nk_v),
                            (ti_v, tj_v, kk_v),
                            cc_v, vv_v, rv_v, ff_v, None, 0.0,
                        )
                    # Supplement deep drops (>= DAMPED_MIN_FALL) with calibrated damped per-ball
                    # speeds only when vacuum exceeds a ball's nominal TOP_SPEED (doubted or
                    # rejected) so sustained air-control glides unlock real drops without
                    # undercutting solid roads or short jumps.
                    min_top = min(TOP_SPEED.values())
                    d_idx = np.nonzero((f >= DAMPED_MIN_FALL) & (v > min_top))[0]
                    if len(d_idx):
                        d_rc = rc[d_idx]
                        d_f = f[d_idx]
                        d_lsl = lsl[d_idx]
                        d_a = a[d_idx]
                        d_dx = pdx[d_a]
                        d_dz = pdz[d_a]
                        d_given = given[d_a]
                        d_v = v[d_idx]
                        vac_band = np.ceil(d_v * SPEED_STEP)
                        for b_name in BALLS:
                            b_need = d_v > TOP_SPEED[b_name]
                            if not np.any(b_need):
                                continue
                            b_params = BALL_FLIGHT_PARAMS[b_name]
                            b_raw, b_t = required_launch_speed(
                                d_rc, d_f, d_lsl, d_dx, d_dz, b_params,
                                sag=SAG, thrust_scale=AIR_THRUST_SCALE,
                            )
                            b_raw = b_raw * np.hypot(1.0, d_lsl)
                            b_v = np.sqrt(np.maximum(b_raw * b_raw - d_given, 0.0))
                            b_band = np.ceil(b_v * SPEED_STEP)
                            b_cap = (TOP_SPEED[b_name] + BALL_FLIGHT_MARGIN.get(b_name, FLIGHT_SPEED_MARGIN)) * SPEED_STEP + 1e-6
                            better = b_need & np.isfinite(b_t) & (b_band < vac_band) & (b_band <= b_cap)
                            if not np.any(better):
                                continue
                            b_pos = np.nonzero(better)[0]
                            b_cost = (
                                np.maximum(d_rc[b_pos] * CELL, FLIGHT_TIME_CELLS * b_t[b_pos])
                                + FLIGHT_COST
                                + DAMPED_GLIDE_COST
                                + band_pen
                                + SPEED_COST * np.maximum(0.0, b_v[b_pos] - EASY)
                            )
                            for loc_k, cc_v, vv_v, rv_v, tt_v in zip(
                                d_idx[b_pos].tolist(),
                                b_cost.tolist(), b_v[b_pos].tolist(),
                                b_raw[b_pos].tolist(), b_t[b_pos].tolist(),
                            ):
                                yield (
                                    (ni_l[loc_k], nj_l[loc_k], nk_l[loc_k]),
                                    (ti_l[loc_k], tj_l[loc_k], kk_l[loc_k]),
                                    cc_v, vv_v, rv_v, ff_l[loc_k], b_name, tt_v,
                                )
                    any_[a, c] = False

    def _flight_edge_kind(
        self,
        node: Node,
        speed: float,
        fall: float,
        only_ball: str | None,
        air_frames: float = 0.0,
    ) -> int:
        del air_frames
        part = self.in_way.get(node) or self.on_top.get(node)
        if part in self.blockers:
            return self.kind(('blocked launch', part_kind(part)))
        sb = math.ceil(speed * SPEED_STEP) / SPEED_STEP
        fb = _band(fall, FALLS)
        if only_ball is not None:
            return self.kind(('flight', sb, fb, only_ball))
        return self.kind(('flight', sb, fb))

    def _record_flight_condition(
        self, node: Node, step: Node, raw_speed: float,
        only_ball: str | None, air_frames: float,
    ) -> None:
        if only_ball is not None:
            bkey = (node, step, only_ball)
            old_b = self.flight_conditions_ball.get(bkey)
            if old_b is None or raw_speed < old_b.speed or (
                raw_speed == old_b.speed and air_frames > old_b.air_frames
            ):
                self.flight_conditions_ball[bkey] = Flight(raw_speed, air_frames)
            old = self.flight_conditions.get((node, step))
            if old is None:
                self.flight_conditions[(node, step)] = Flight(raw_speed, air_frames)
            return
        old = self.flight_conditions.get((node, step))
        if old is None or raw_speed < old.speed:
            self.flight_conditions[(node, step)] = Flight(raw_speed, air_frames)

    def _long_arc_clear(
        self,
        x0: float, y0: float, z0: float,
        x1: float, y1: float, z1: float,
        v0: float, t_air: float,
        ball: str,
        land_switch: str | None,
    ) -> bool:
        """Check damped long-drop arc for solid/floor occlusion and foreign trafo crossings."""
        if t_air <= 0.0:
            return True
        dx = x1 - x0
        dz = z1 - z0
        dist = math.hypot(dx, dz)
        inv_cell = 1.0 / CELL
        if dist > 1e-12:
            ux, uz = dx / dist, dz / dist
            layers_get = self.ground.layers.get
            prev_h = y0
            min_back = y0
            opp_rise = 0.0
            max_drop = 0.0
            lip_rising = True
            for k_b in range(1, 11):
                hs_b = layers_get((math.floor((x0 - ux * k_b) * inv_cell), math.floor((z0 - uz * k_b) * inv_cell)))
                if not hs_b:
                    if k_b <= LAUNCH_SLOPE_CELLS:
                        lip_rising = False
                    break
                best_h = min(hs_b, key=lambda hv: abs(hv - prev_h))
                if abs(best_h - prev_h) > MOST_RISE:
                    if k_b <= LAUNCH_SLOPE_CELLS:
                        lip_rising = False
                    break
                if k_b <= LAUNCH_SLOPE_CELLS and (prev_h - best_h) <= 0.05 * CELL:
                    lip_rising = False
                if best_h < min_back:
                    min_back = best_h
                elif best_h - min_back > opp_rise:
                    opp_rise = best_h - min_back
                if best_h - y0 > max_drop:
                    max_drop = best_h - y0
                prev_h = best_h
            if not lip_rising and (y0 - min_back) >= 0.35 and opp_rise >= 0.25 and max_drop < 0.5:
                return False
            if not lip_rising:
                hs_f = layers_get((math.floor((x0 + ux) * inv_cell), math.floor((z0 + uz) * inv_cell)))
                if hs_f and any(y0 + 0.30 <= hv <= y0 + OVERHEAD for hv in hs_f):
                    return False
        n_samples = int(math.ceil(dist * inv_cell))
        if n_samples < 6:
            n_samples = 6
        params = BALL_FLIGHT_PARAMS[ball]
        k = params.drag
        vt = params.gravity / k
        dt = t_air / (n_samples + 1)
        kdt = k * dt
        step_e = math.exp(-kdt) if kdt < 700.0 else 0.0
        a_step = -math.expm1(-(kdt if kdt < 700.0 else 700.0)) / k
        if dist > 1e-12:
            kt_tot = k * t_air
            a_tot = -math.expm1(-(kt_tot if kt_tot < 700.0 else 700.0)) / k
            b_tot = (t_air - a_tot) / k
            inv_d = 1.0 / dist
            ux = dx * inv_d
            uz = dz * inv_d
            ax = -ux if ux < 0.0 else ux
            az = -uz if uz < 0.0 else uz
            max_a = params.air_accel * AIR_THRUST_SCALE / (ax if ax >= az else az)
            if b_tot > 1e-12:
                a_used = (dist - v0 * a_tot) / b_tot
                if a_used < 0.0:
                    a_used = 0.0
                elif a_used > max_a:
                    a_used = max_a
            else:
                a_used = 0.0
            a_over_k = a_used / k
        else:
            ux = 0.0
            uz = 0.0
            a_over_k = 0.0

        layers_get = self.ground.layers.get
        spans_get = self.ground.spans.get if self.ground.spans else None
        floor = math.floor
        hi_cap = y0 + OVERHEAD
        clear_th = CLEAR
        ball_up_clear = BALL_UP + CLEAR
        u_i = floor(x0 * inv_cell)
        u_j = floor(z0 * inv_cell)
        v_i = floor(x1 * inv_cell)
        v_j = floor(z1 * inv_cell)
        a_t = 0.0
        t_cur = 0.0
        for _ in range(n_samples):
            t_cur += dt
            a_t = a_t * step_e + a_step
            t_minus_a = t_cur - a_t
            py = y0 - vt * t_minus_a
            r_m = v0 * a_t + a_over_k * t_minus_a
            ci = floor((x0 + ux * r_m) * inv_cell)
            cj = floor((z0 + uz * r_m) * inv_cell)
            if (ci == u_i and cj == u_j) or (ci == v_i and cj == v_j):
                continue
            cell = (ci, cj)
            hs = layers_get(cell)
            if hs:
                py_c = py + clear_th
                if len(hs) == 1:
                    h = hs[0]
                    if py_c < h < hi_cap:
                        return False
                else:
                    for h in hs:
                        if py_c < h < hi_cap:
                            return False
            if spans_get is not None:
                sp = spans_get(cell)
                if sp:
                    py_u = py + ball_up_clear
                    py_t = py + 1.8
                    for under, top in sp:
                        if under < py_u and top > py_t:
                            return False
        trafos = self.trafos
        if trafos:
            r = TRAFO_REACH
            r_sq = r * r
            x_lo = (x0 if x0 < x1 else x1) - r
            x_hi = (x0 if x0 > x1 else x1) + r
            z_lo = (z0 if z0 < z1 else z1) - r
            z_hi = (z0 if z0 > z1 else z1) + r
            y_lo = (y0 if y0 < y1 else y1) + BALL_UP - r
            y_hi = (y0 if y0 > y1 else y1) + BALL_UP + r
            pts_x: list[float] | None = None
            pts_y: list[float] | None = None
            pts_z: list[float] | None = None
            last_t = -1.0
            last_kind: str | None = None
            for tx, ty, tz, kind in trafos:
                if not (x_lo <= tx <= x_hi and z_lo <= tz <= z_hi and y_lo <= ty <= y_hi):
                    continue
                if pts_x is None:
                    xs, ys, zs = damped_arc_points(
                        x0, y0, z0, x1, z1, v0, 0.0, t_air, params,
                        samples=n_samples, thrust_scale=AIR_THRUST_SCALE,
                    )
                    pts_x = [x0, *xs.tolist(), x1]
                    pts_y = [y0 + BALL_UP, *(py + BALL_UP for py in ys.tolist()), y1 + BALL_UP]
                    pts_z = [z0, *zs.tolist(), z1]
                for seg_i in range(len(pts_x) - 1):
                    t_hit = _seg_sphere_param(
                        pts_x[seg_i], pts_y[seg_i], pts_z[seg_i],
                        pts_x[seg_i + 1], pts_y[seg_i + 1], pts_z[seg_i + 1],
                        tx, ty, tz, r_sq,
                    )
                    if t_hit is not None and seg_i + t_hit > last_t:
                        last_t = seg_i + t_hit
                        last_kind = kind
            if last_kind is not None and last_kind != ball and last_kind != land_switch:
                return False
        return True

    def _update_rim_buckets(
        self,
        rim_buckets: dict[tuple[int, int, int, int], tuple[float, int, Node]],
        nodes,
        y_min: float,
    ) -> None:
        """Populate outward-facing `(bi, bj, hb, face_id)` launch buckets deterministically."""
        layers = self.ground.layers
        layers_get = layers.get
        rcell = LONG_DROP_RIM_CELL
        min_fall = LONG_DROP_MIN_FALL
        level_th = LEVEL
        floor = math.floor
        abs_ = abs
        for node in nodes:
            i_n, j_n, k_n = node
            h = layers[(i_n, j_n)][k_n]
            if h - y_min < min_fall:
                continue
            hb = floor(h * 0.25)
            bi = i_n // rcell
            bj = j_n // rcell
            # Face 0: +X
            nhs = layers_get((i_n + 1, j_n))
            if not nhs or (abs_(nhs[0] - h) > level_th if len(nhs) == 1 else all(abs_(nh - h) > level_th for nh in nhs)):
                bkey = (bi, bj, hb, 0)
                prev = rim_buckets.get(bkey)
                if prev is None or h > prev[0] or (h == prev[0] and (i_n > prev[1] or (i_n == prev[1] and node < prev[2]))):
                    rim_buckets[bkey] = (h, i_n, node)
            # Face 1: -X
            nhs = layers_get((i_n - 1, j_n))
            if not nhs or (abs_(nhs[0] - h) > level_th if len(nhs) == 1 else all(abs_(nh - h) > level_th for nh in nhs)):
                bkey = (bi, bj, hb, 1)
                ext = -i_n
                prev = rim_buckets.get(bkey)
                if prev is None or h > prev[0] or (h == prev[0] and (ext > prev[1] or (ext == prev[1] and node < prev[2]))):
                    rim_buckets[bkey] = (h, ext, node)
            # Face 2: +Z
            nhs = layers_get((i_n, j_n + 1))
            if not nhs or (abs_(nhs[0] - h) > level_th if len(nhs) == 1 else all(abs_(nh - h) > level_th for nh in nhs)):
                bkey = (bi, bj, hb, 2)
                prev = rim_buckets.get(bkey)
                if prev is None or h > prev[0] or (h == prev[0] and (j_n > prev[1] or (j_n == prev[1] and node < prev[2]))):
                    rim_buckets[bkey] = (h, j_n, node)
            # Face 3: -Z
            nhs = layers_get((i_n, j_n - 1))
            if not nhs or (abs_(nhs[0] - h) > level_th if len(nhs) == 1 else all(abs_(nh - h) > level_th for nh in nhs)):
                bkey = (bi, bj, hb, 3)
                ext = -j_n
                prev = rim_buckets.get(bkey)
                if prev is None or h > prev[0] or (h == prev[0] and (ext > prev[1] or (ext == prev[1] and node < prev[2]))):
                    rim_buckets[bkey] = (h, ext, node)

    def _update_land_buckets(
        self,
        land_buckets: dict[tuple[int, int, int], tuple[int, float, Node]],
        cell_items,
        y_max: float,
    ) -> None:
        """Populate `(bi, bj, hb)` landing buckets deterministically (prefer wide, high, smallest node)."""
        open_k = self._kinds.get(('roll', 'open'), -1)
        edge_k = self._kinds.get(('roll', 'edge'), -1)
        narrow_k = self._kinds.get(('roll', 'narrow'), -1)
        width_get = self.width.get
        lcell = LONG_DROP_LAND_CELL
        min_fall = LONG_DROP_MIN_FALL
        floor = math.floor
        inv6 = 1.0 / 6.0
        for (i_n, j_n), hs in cell_items:
            bi = i_n // lcell
            bj = j_n // lcell
            if len(hs) == 1:
                h = hs[0]
                if y_max - h < min_fall:
                    continue
                node = (i_n, j_n, 0)
                wk = width_get(node, -1)
                rank = 0 if wk == open_k else 1 if wk == edge_k else 2 if wk == narrow_k else 3
                bkey = (bi, bj, floor(h * inv6))
                prev = land_buckets.get(bkey)
                if prev is None or rank < prev[0] or (rank == prev[0] and (h > prev[1] or (h == prev[1] and node < prev[2]))):
                    land_buckets[bkey] = (rank, h, node)
            else:
                for k_n, h in enumerate(hs):
                    if y_max - h < min_fall:
                        continue
                    node = (i_n, j_n, k_n)
                    wk = width_get(node, -1)
                    rank = 0 if wk == open_k else 1 if wk == edge_k else 2 if wk == narrow_k else 3
                    bkey = (bi, bj, floor(h * inv6))
                    prev = land_buckets.get(bkey)
                    if prev is None or rank < prev[0] or (rank == prev[0] and (h > prev[1] or (h == prev[1] and node < prev[2]))):
                        land_buckets[bkey] = (rank, h, node)

    def _query_long_drop_pairs(
        self,
        rim_x: np.ndarray,
        rim_y: np.ndarray,
        rim_z: np.ndarray,
        land_x: np.ndarray,
        land_y: np.ndarray,
        land_z: np.ndarray,
    ) -> tuple[np.ndarray, np.ndarray, np.ndarray, np.ndarray, np.ndarray, np.ndarray] | None:
        """Return candidate `(u, v, f, r, dx, dz)` arrays surviving exact height/reach bounds."""
        nr = len(rim_x)
        nl = len(land_x)
        if nr == 0 or nl == 0:
            return None
        min_reach = float(FLIGHT) * CELL
        min_reach_sq = min_reach * min_reach
        cap_dist = float(LONG_FLIGHT_CAP) * CELL
        min_fall = LONG_DROP_MIN_FALL

        pair_u: list[np.ndarray] = []
        pair_v: list[np.ndarray] = []
        pair_f: list[np.ndarray] = []
        pair_r: list[np.ndarray] = []
        pair_dx: list[np.ndarray] = []
        pair_dz: list[np.ndarray] = []

        def filter_and_append(u_loc: np.ndarray, v_loc: np.ndarray) -> None:
            f_loc = rim_y[u_loc] - land_y[v_loc]
            ok_f = f_loc >= min_fall
            if not np.any(ok_f):
                return
            if not np.all(ok_f):
                u_loc = u_loc[ok_f]
                v_loc = v_loc[ok_f]
                f_loc = f_loc[ok_f]
            dx_loc = land_x[v_loc] - rim_x[u_loc]
            dz_loc = land_z[v_loc] - rim_z[u_loc]
            r2_loc = dx_loc * dx_loc + dz_loc * dz_loc
            ok_r = r2_loc > min_reach_sq
            if not np.any(ok_r):
                return
            if not np.all(ok_r):
                u_loc = u_loc[ok_r]
                v_loc = v_loc[ok_r]
                f_loc = f_loc[ok_r]
                dx_loc = dx_loc[ok_r]
                dz_loc = dz_loc[ok_r]
                r2_loc = r2_loc[ok_r]
            r_loc = np.sqrt(r2_loc)
            f_sag = f_loc + SAG
            sqrt_fsag = np.sqrt(f_sag)
            feas = np.zeros(len(u_loc), dtype=bool)
            for _, v_lim, inv_k, two_over_g, _, a_diag_over_g in _LONG_DROP_BALL_BOUNDS:
                a_ub = np.minimum(inv_k, math.sqrt(two_over_g) * sqrt_fsag)
                feas |= r_loc <= (v_lim * a_ub + a_diag_over_g * f_sag + 1e-5)
            feas &= r_loc <= cap_dist + 1e-9
            if not np.any(feas):
                return
            pair_u.append(u_loc[feas])
            pair_v.append(v_loc[feas])
            pair_f.append(f_loc[feas])
            pair_r.append(r_loc[feas])
            pair_dx.append(dx_loc[feas])
            pair_dz.append(dz_loc[feas])

        if _HAS_SCIPY:
            ly_ord = np.argsort(land_y, kind='mergesort').astype(np.int32)
            n_slabs = min(16, max(4, nl // 256)) if (nl >= 256 and nr * nl >= 200_000) else 1
            step = (nl + n_slabs - 1) // n_slabs
            chain = itertools.chain.from_iterable
            for s0 in range(0, nl, step):
                s_idx = ly_ord[s0 : s0 + step]
                s_lo = float(land_y[s_idx[0]])
                act = np.nonzero(rim_y - s_lo >= min_fall)[0]
                if len(act) == 0:
                    continue
                rmax_s = _max_reach_vec(rim_y[act] - s_lo)
                keep_a = rmax_s > min_reach
                if not np.any(keep_a):
                    continue
                act = act[keep_a]
                rmax_s = np.minimum(rmax_s[keep_a] + 1e-5, cap_dist)
                tree = _cKDTree(np.column_stack((land_x[s_idx], land_z[s_idx])))
                lists = tree.query_ball_point(np.column_stack((rim_x[act], rim_z[act])), rmax_s)
                lens = np.fromiter((len(c) for c in lists), dtype=np.int32, count=len(lists))
                total_p = int(lens.sum())
                if total_p == 0:
                    continue
                u_loc = np.repeat(act.astype(np.int32), lens)
                v_flat = np.fromiter(chain(lists), dtype=np.int32, count=total_p)
                filter_and_append(u_loc, s_idx[v_flat])
        else:
            y_lo = float(land_y.min())
            rmax_all = _max_reach_vec(rim_y - y_lo)
            for ui in range(nr):
                rmax = float(rmax_all[ui])
                if rmax <= min_reach:
                    continue
                d_xz = np.hypot(land_x - rim_x[ui], land_z - rim_z[ui])
                vi = np.nonzero(d_xz <= rmax)[0].astype(np.int32)
                if len(vi):
                    filter_and_append(np.full(len(vi), ui, dtype=np.int32), vi)

        if not pair_u:
            return None
        if len(pair_u) == 1:
            return pair_u[0], pair_v[0], pair_f[0], pair_r[0], pair_dx[0], pair_dz[0]
        return (
            np.concatenate(pair_u),
            np.concatenate(pair_v),
            np.concatenate(pair_f),
            np.concatenate(pair_r),
            np.concatenate(pair_dx),
            np.concatenate(pair_dz),
        )

    def _eval_long_drop_subset(
        self,
        rim_nodes: list[Node],
        rim_x: np.ndarray,
        rim_y: np.ndarray,
        rim_z: np.ndarray,
        land_nodes: list[Node],
        land_x: np.ndarray,
        land_y: np.ndarray,
        land_z: np.ndarray,
        land_zid: np.ndarray,
        n_zones: int,
        *,
        record_top2: list[_LongDropBallTop2] | None = None,
    ) -> tuple[list[tuple[Node, Node, float, float, float, float, str | None, float]], ...]:
        """Evaluate damped long-drop pairs and return per-ball emitted records `(Wood, Stone, Paper)`."""
        out_by_ball: tuple[list, list, list] = ([], [], [])
        pairs = self._query_long_drop_pairs(rim_x, rim_y, rim_z, land_x, land_y, land_z)
        if pairs is None:
            if record_top2 is not None:
                record_top2.extend((_empty_ball_top2(), _empty_ball_top2(), _empty_ball_top2()))
            return out_by_ball
        all_u, all_v, all_f, all_r, all_dx, all_dz = pairs
        f_sag = all_f + SAG
        sqrt_fsag = np.sqrt(f_sag)
        all_gain = hull_gain(all_dx, all_dz)
        switch_get = self.switch.get
        n_zones_i64 = np.int64(n_zones)
        arc_clear = self._long_arc_clear
        rim_i = np.array([n[0] for n in rim_nodes], dtype=np.int32) if record_top2 is not None else None
        rim_j = np.array([n[1] for n in rim_nodes], dtype=np.int32) if record_top2 is not None else None
        land_i = np.array([n[0] for n in land_nodes], dtype=np.int32) if record_top2 is not None else None
        land_j = np.array([n[1] for n in land_nodes], dtype=np.int32) if record_top2 is not None else None

        for b_idx, (b_name, v_lim, inv_k, two_over_g, a_over_g, _) in enumerate(_LONG_DROP_BALL_BOUNDS):
            a_ub = np.minimum(inv_k, math.sqrt(two_over_g) * sqrt_fsag)
            cand_idx = np.nonzero(all_r <= (v_lim * a_ub + a_over_g * all_gain * f_sag + 1e-5))[0]
            if len(cand_idx) == 0:
                if record_top2 is not None:
                    record_top2.append(_empty_ball_top2())
                continue
            bp = BALL_FLIGHT_PARAMS[b_name]
            kb = bp.drag
            fc = all_f[cand_idx]
            rc = all_r[cand_idx]
            gc = all_gain[cand_idx]
            t_c = fall_time_frames(fc + SAG, 0.0, bp)
            fin_t = np.isfinite(t_c)
            t_safe = np.where(fin_t, t_c, 0.0)
            a_int = -np.expm1(-np.minimum(kb * t_safe, 700.0)) / kb
            s_disp = (bp.air_accel * AIR_THRUST_SCALE * gc) * (t_safe - a_int) / kb
            with np.errstate(divide='ignore', invalid='ignore'):
                v_c = np.where(fin_t & (a_int > 1e-9), np.maximum(0.0, (rc - s_disp) / a_int), np.inf)
            ok_local = fin_t & (v_c <= TOP_SPEED[b_name] + 1e-9)
            if not np.any(ok_local):
                if record_top2 is not None:
                    record_top2.append(_empty_ball_top2())
                continue
            ok_pos = np.nonzero(ok_local)[0]
            ok_pair = cand_idx[ok_pos]
            u_ok = all_u[ok_pair]
            v_ok = all_v[ok_pair]
            vr_ok = v_c[ok_pos]
            rv_ok = rc[ok_pos]
            fv_ok = fc[ok_pos]
            tv_ok = t_c[ok_pos]
            zid_ok = land_zid[v_ok]
            zkey_ok = u_ok.astype(np.int64) * n_zones_i64 + zid_ok.astype(np.int64)
            order = np.lexsort((v_ok, rv_ok, vr_ok, zkey_ok))
            zk_s = zkey_ok[order]
            if len(zk_s) > 2:
                keep2 = np.ones(len(zk_s), dtype=bool)
                keep2[2:] = zk_s[2:] != zk_s[:-2]
                pick = order[keep2]
                zk_p = zk_s[keep2]
            else:
                pick = order
                zk_p = zk_s

            u_p = u_ok[pick]
            v_p = v_ok[pick]
            vr_p = vr_ok[pick]
            rv_p = rv_ok[pick]
            fv_p = fv_ok[pick]
            tv_p = tv_ok[pick]
            emitted_arr = np.zeros(len(pick), dtype=bool) if record_top2 is not None else None
            b_out = out_by_ball[b_idx]
            done_zk = -1
            for row_i, (zk_v, ui, vi, vr, rv, fv, tv) in enumerate(zip(
                zk_p.tolist(), u_p.tolist(), v_p.tolist(),
                vr_p.tolist(), rv_p.tolist(), fv_p.tolist(), tv_p.tolist(),
            )):
                if zk_v == done_zk:
                    continue
                u_node = rim_nodes[ui]
                v_node = land_nodes[vi]
                if arc_clear(
                    float(rim_x[ui]), float(rim_y[ui]), float(rim_z[ui]),
                    float(land_x[vi]), float(land_y[vi]), float(land_z[vi]),
                    vr, tv, b_name, switch_get(v_node),
                ):
                    cost = (
                        (rv if rv >= FLIGHT_TIME_CELLS * tv else FLIGHT_TIME_CELLS * tv)
                        + FLIGHT_COST
                        + LONG_DROP_COST
                        + (SPEED_COST * (vr - EASY) if vr > EASY else 0.0)
                    )
                    b_out.append((u_node, v_node, cost, vr, vr, fv, b_name, tv))
                    done_zk = zk_v
                    if emitted_arr is not None:
                        emitted_arr[row_i] = True
            if record_top2 is not None:
                assert rim_i is not None and rim_j is not None and land_i is not None and land_j is not None and emitted_arr is not None
                ui_c = rim_i[u_p]
                uj_c = rim_j[u_p]
                vi_c = land_i[v_p]
                vj_c = land_j[v_p]
                record_top2.append(_LongDropBallTop2(
                    u_idx=u_p,
                    v_idx=v_p,
                    z_id=zid_ok[pick],
                    zkey=zk_p,
                    vr=vr_p,
                    rv=rv_p,
                    fv=fv_p,
                    tv=tv_p,
                    bi0=np.minimum(ui_c - 11, vi_c - 1),
                    bi1=np.maximum(ui_c + 11, vi_c + 1),
                    bj0=np.minimum(uj_c - 11, vj_c - 1),
                    bj1=np.maximum(uj_c + 11, vj_c + 1),
                    emitted=emitted_arr,
                ))
        return out_by_ball

    def _long_drop_flights(self, *, save_cache: list[_LongDropCache] | None = None):
        """Emit calibrated damped glide edges beyond `FLIGHT` for tall drops (`fall >= LONG_DROP_MIN_FALL`)."""
        layers = self.ground.layers
        if not self.rim or not layers:
            return
        y_min = math.inf
        y_max = -math.inf
        for hs in layers.values():
            if hs[0] < y_min:
                y_min = hs[0]
            if hs[-1] > y_max:
                y_max = hs[-1]
        if y_max - y_min < LONG_DROP_MIN_FALL:
            if save_cache is not None:
                ef = np.empty(0, dtype=np.float64)
                save_cache.append(_LongDropCache(y_min, y_max, {}, [], ef, {}, [], ef, [], None))
            return

        # 1) Coarse outward-facing launch representatives from static rim per 6x6x4 bucket
        # (track +X/-X/+Z/-Z open edges separately so a back rim never shadows a front cliff).
        rim_buckets: dict[tuple[int, int, int, int], tuple[float, int, Node]] = {}
        self._update_rim_buckets(rim_buckets, self.rim, y_min)
        if not rim_buckets:
            if save_cache is not None:
                ef = np.empty(0, dtype=np.float64)
                save_cache.append(_LongDropCache(y_min, y_max, rim_buckets, [], ef, {}, [], ef, [], None))
            return
        rim_nodes = sorted({item[2] for item in rim_buckets.values()})

        # 2) Coarse landing representatives preferring wide open floors over narrow ridges.
        land_buckets: dict[tuple[int, int, int], tuple[int, float, Node]] = {}
        self._update_land_buckets(land_buckets, layers.items(), y_max)
        if not land_buckets:
            if save_cache is not None:
                rim_y = np.array([layers[n[:2]][n[2]] for n in rim_nodes], dtype=np.float64)
                ef = np.empty(0, dtype=np.float64)
                save_cache.append(_LongDropCache(y_min, y_max, rim_buckets, rim_nodes, rim_y, land_buckets, [], ef, [], None))
            return
        land_nodes = [item[2] for _, item in sorted(land_buckets.items())]
        if not _HAS_SCIPY and len(land_nodes) > 2048:
            return
        land_x = np.array([(n[0] + 0.5) * CELL for n in land_nodes], dtype=np.float64)
        land_y = np.array([layers[n[:2]][n[2]] for n in land_nodes], dtype=np.float64)
        land_z = np.array([(n[1] + 0.5) * CELL for n in land_nodes], dtype=np.float64)
        zcell = LONG_DROP_ZONE_CELL
        inv_z = 1.0 / float(zcell)
        floor = math.floor
        land_zone_tuples = [
            (n[0] // zcell, n[1] // zcell, floor(y * inv_z))
            for n, y in zip(land_nodes, land_y.tolist())
        ]
        zones = sorted(set(land_zone_tuples))
        zone_to_id = {z: zid for zid, z in enumerate(zones)}
        land_zid = np.fromiter(
            (zone_to_id[z] for z in land_zone_tuples), dtype=np.int32, count=len(land_nodes),
        )
        rim_x = np.array([(n[0] + 0.5) * CELL for n in rim_nodes], dtype=np.float64)
        rim_y = np.array([layers[n[:2]][n[2]] for n in rim_nodes], dtype=np.float64)
        rim_z = np.array([(n[1] + 0.5) * CELL for n in rim_nodes], dtype=np.float64)

        top2_list: list[_LongDropBallTop2] | None = [] if save_cache is not None else None
        out_by_ball = self._eval_long_drop_subset(
            rim_nodes, rim_x, rim_y, rim_z,
            land_nodes, land_x, land_y, land_z,
            land_zid, len(zones),
            record_top2=top2_list,
        )
        if save_cache is not None and top2_list is not None:
            save_cache.append(_LongDropCache(
                y_min=y_min,
                y_max=y_max,
                rim_buckets=rim_buckets,
                rim_nodes=rim_nodes,
                rim_y=rim_y,
                land_buckets=land_buckets,
                land_nodes=land_nodes,
                land_y=land_y,
                zones=zones,
                top2_by_ball=(top2_list[0], top2_list[1], top2_list[2]),
            ))
        for b_out in out_by_ball:
            yield from b_out

    def _long_drop_flights_from_base(
        self,
        base_ways: Ways,
        changed_cells: set[tuple[int, int]],
        min_i: int,
        max_i: int,
        min_j: int,
        max_j: int,
    ):
        """Incrementally update long-drop damped glides from static `base_ways._long_drop_cache`."""
        cache = base_ways._long_drop_cache
        layers = self.ground.layers
        base_layers = base_ways.ground.layers
        if cache is None or not self.rim or not layers:
            return
        extreme_touched = False
        c_ymin, c_ymax = cache.y_min, cache.y_max
        for c in changed_cells:
            ohs = base_layers.get(c)
            if ohs and (ohs[0] <= c_ymin or ohs[-1] >= c_ymax):
                extreme_touched = True
                break
            nhs = layers.get(c)
            if nhs and (nhs[0] < c_ymin or nhs[-1] > c_ymax):
                extreme_touched = True
                break
        if extreme_touched:
            y_min = math.inf
            y_max = -math.inf
            for hs in layers.values():
                if hs[0] < y_min:
                    y_min = hs[0]
                if hs[-1] > y_max:
                    y_max = hs[-1]
            if y_max - y_min < LONG_DROP_MIN_FALL:
                return
            if y_min != c_ymin or y_max != c_ymax:
                yield from self._long_drop_flights()
                return
        elif c_ymax - c_ymin < LONG_DROP_MIN_FALL:
            return

        if cache.top2_by_ball is None or not cache.rim_nodes or not cache.land_nodes:
            yield from self._long_drop_flights()
            return

        # 1) Patch rim buckets within Chebyshev radius 2 of changed_cells.
        rcell = LONG_DROP_RIM_CELL
        dirty_rim_bij: set[tuple[int, int]] = set()
        for ci, cj in changed_cells:
            b_i0, b_i1 = (ci - 2) // rcell, (ci + 2) // rcell
            b_j0, b_j1 = (cj - 2) // rcell, (cj + 2) // rcell
            for bi in range(b_i0, b_i1 + 1):
                for bj in range(b_j0, b_j1 + 1):
                    dirty_rim_bij.add((bi, bj))
        rim_buckets = {
            k: v for k, v in cache.rim_buckets.items() if (k[0], k[1]) not in dirty_rim_bij
        }
        rim_set = self.rim
        layers_get = layers.get
        dirty_rim_candidates: list[Node] = []
        for bi, bj in dirty_rim_bij:
            i0 = bi * rcell
            j0 = bj * rcell
            for i_n in range(i0, i0 + rcell):
                for j_n in range(j0, j0 + rcell):
                    hs = layers_get((i_n, j_n))
                    if hs:
                        for k_n in range(len(hs)):
                            nd = (i_n, j_n, k_n)
                            if nd in rim_set:
                                dirty_rim_candidates.append(nd)
        if dirty_rim_candidates:
            self._update_rim_buckets(rim_buckets, dirty_rim_candidates, c_ymin)
        if not rim_buckets:
            return
        new_rim_set = {item[2] for item in rim_buckets.values()}
        base_rim_y = cache.rim_y.tolist()
        base_rim_h = dict(zip(cache.rim_nodes, base_rim_y))
        dirty_base_ui = np.zeros(len(cache.rim_nodes), dtype=bool)
        for ui, u_node in enumerate(cache.rim_nodes):
            if u_node not in new_rim_set or layers[u_node[:2]][u_node[2]] != base_rim_y[ui]:
                dirty_base_ui[ui] = True
        added_rim_nodes = sorted(
            u for u in new_rim_set
            if u not in base_rim_h or layers[u[:2]][u[2]] != base_rim_h[u]
        )

        # 2) Patch land buckets within Chebyshev radius 1 of changed_cells.
        lcell = LONG_DROP_LAND_CELL
        dirty_land_bij: set[tuple[int, int]] = set()
        for ci, cj in changed_cells:
            b_i0, b_i1 = (ci - 1) // lcell, (ci + 1) // lcell
            b_j0, b_j1 = (cj - 1) // lcell, (cj + 1) // lcell
            for bi in range(b_i0, b_i1 + 1):
                for bj in range(b_j0, b_j1 + 1):
                    dirty_land_bij.add((bi, bj))
        land_buckets = {
            k: v for k, v in cache.land_buckets.items() if (k[0], k[1]) not in dirty_land_bij
        }
        dirty_land_items: list[tuple[tuple[int, int], list[float]]] = []
        for bi, bj in dirty_land_bij:
            i0 = bi * lcell
            j0 = bj * lcell
            for i_n in range(i0, i0 + lcell):
                for j_n in range(j0, j0 + lcell):
                    hs = layers_get((i_n, j_n))
                    if hs:
                        dirty_land_items.append(((i_n, j_n), hs))
        if dirty_land_items:
            self._update_land_buckets(land_buckets, dirty_land_items, c_ymax)
        if not land_buckets:
            return
        new_land_nodes = [item[2] for _, item in sorted(land_buckets.items())]
        if not _HAS_SCIPY and len(new_land_nodes) > 2048:
            return
        new_land_set = set(new_land_nodes)
        base_land_y = cache.land_y.tolist()
        base_land_h = dict(zip(cache.land_nodes, base_land_y))
        zcell = LONG_DROP_ZONE_CELL
        inv_z = 1.0 / float(zcell)
        floor = math.floor
        dirty_zone_set: set[tuple[int, int, int]] = set()
        for v_node, old_y in zip(cache.land_nodes, base_land_y):
            if v_node not in new_land_set or layers[v_node[:2]][v_node[2]] != old_y:
                dirty_zone_set.add((v_node[0] // zcell, v_node[1] // zcell, floor(old_y * inv_z)))
        for v_node in new_land_nodes:
            new_y = layers[v_node[:2]][v_node[2]]
            old_y = base_land_h.get(v_node)
            if old_y is None or old_y != new_y:
                dirty_zone_set.add((v_node[0] // zcell, v_node[1] // zcell, floor(new_y * inv_z)))

        if (
            len(added_rim_nodes) * 3 > len(new_rim_set)
            or len(dirty_zone_set) > max(8, len(cache.zones) // 3)
        ):
            yield from self._long_drop_flights()
            return

        dirty_base_zid = np.fromiter(
            (z in dirty_zone_set for z in cache.zones), dtype=bool, count=len(cache.zones),
        )

        # 3) 2D prefix sum over changed_cells for O(1) bbox occlusion checks.
        span_i = max_i - min_i + 1
        span_j = max_j - min_j + 1
        cmark = np.zeros((span_i, span_j), dtype=np.int32)
        cmark[
            np.fromiter((c[0] - min_i for c in changed_cells), dtype=np.int32, count=len(changed_cells)),
            np.fromiter((c[1] - min_j for c in changed_cells), dtype=np.int32, count=len(changed_cells)),
        ] = 1
        cs = np.zeros((span_i + 1, span_j + 1), dtype=np.int32)
        np.cumsum(cmark, axis=0, out=cs[1:, 1:])
        np.cumsum(cs[1:, 1:], axis=1, out=cs[1:, 1:])

        # 4) Re-evaluate the two small disjoint fresh slices:
        #    (a) added_rim_nodes x all new_land_nodes
        #    (b) clean_rim_nodes x new_land_nodes in dirty_zone_set
        added_out: tuple[list, list, list] = ([], [], [])
        dzone_out: tuple[list, list, list] = ([], [], [])
        if added_rim_nodes or dirty_zone_set:
            nl_y_list = [layers[n[:2]][n[2]] for n in new_land_nodes]
            nl_zones = [
                (n[0] // zcell, n[1] // zcell, floor(y * inv_z))
                for n, y in zip(new_land_nodes, nl_y_list)
            ]
            if added_rim_nodes:
                all_z = sorted(set(nl_zones))
                z_map = {z: zid for zid, z in enumerate(all_z)}
                nl_zid = np.fromiter((z_map[z] for z in nl_zones), dtype=np.int32, count=len(new_land_nodes))
                added_out = self._eval_long_drop_subset(
                    added_rim_nodes,
                    np.array([(n[0] + 0.5) * CELL for n in added_rim_nodes], dtype=np.float64),
                    np.array([layers[n[:2]][n[2]] for n in added_rim_nodes], dtype=np.float64),
                    np.array([(n[1] + 0.5) * CELL for n in added_rim_nodes], dtype=np.float64),
                    new_land_nodes,
                    np.array([(n[0] + 0.5) * CELL for n in new_land_nodes], dtype=np.float64),
                    np.asarray(nl_y_list, dtype=np.float64),
                    np.array([(n[1] + 0.5) * CELL for n in new_land_nodes], dtype=np.float64),
                    nl_zid,
                    len(all_z),
                )
            if dirty_zone_set:
                dz_indices = [i for i, z in enumerate(nl_zones) if z in dirty_zone_set]
                if dz_indices:
                    clean_rim_nodes = [
                        u for u, dirty in zip(cache.rim_nodes, dirty_base_ui.tolist()) if not dirty
                    ]
                    if clean_rim_nodes:
                        dz_land = [new_land_nodes[i] for i in dz_indices]
                        dz_zt = [nl_zones[i] for i in dz_indices]
                        dz_u = sorted(set(dz_zt))
                        dz_map = {z: zid for zid, z in enumerate(dz_u)}
                        dz_zid = np.fromiter((dz_map[z] for z in dz_zt), dtype=np.int32, count=len(dz_land))
                        dzone_out = self._eval_long_drop_subset(
                            clean_rim_nodes,
                            np.array([(n[0] + 0.5) * CELL for n in clean_rim_nodes], dtype=np.float64),
                            np.array([layers[n[:2]][n[2]] for n in clean_rim_nodes], dtype=np.float64),
                            np.array([(n[1] + 0.5) * CELL for n in clean_rim_nodes], dtype=np.float64),
                            dz_land,
                            np.array([(n[0] + 0.5) * CELL for n in dz_land], dtype=np.float64),
                            np.array([nl_y_list[i] for i in dz_indices], dtype=np.float64),
                            np.array([(n[1] + 0.5) * CELL for n in dz_land], dtype=np.float64),
                            dz_zid,
                            len(dz_u),
                        )

        # 5) Emit per ball in BALLS order so flight_conditions[(u, v)] tie-breaks match scratch.
        base_rim_nodes = cache.rim_nodes
        base_land_nodes = cache.land_nodes
        switch_get = self.switch.get
        arc_clear = self._long_arc_clear
        for b_idx, b_name in enumerate(BALLS):
            t2 = cache.top2_by_ball[b_idx]
            n_rows = len(t2.u_idx)
            if n_rows:
                clean_grp = (~dirty_base_ui[t2.u_idx]) & (~dirty_base_zid[t2.z_id])
                if np.any(clean_grp):
                    i0 = np.clip(t2.bi0 - min_i, 0, span_i)
                    i1 = np.clip(t2.bi1 - min_i + 1, 0, span_i)
                    j0 = np.clip(t2.bj0 - min_j, 0, span_j)
                    j1 = np.clip(t2.bj1 - min_j + 1, 0, span_j)
                    grp_hit = (cs[i1, j1] - cs[i0, j1] - cs[i1, j0] + cs[i0, j0]) > 0
                    if n_rows > 1:
                        same_next = t2.zkey[:-1] == t2.zkey[1:]
                        if np.any(same_next):
                            pair_hit = grp_hit[:-1] | grp_hit[1:]
                            grp_hit[:-1] = np.where(same_next, pair_hit, grp_hit[:-1])
                            grp_hit[1:] = np.where(same_next, pair_hit, grp_hit[1:])
                    direct = np.nonzero(clean_grp & (~grp_hit) & t2.emitted)[0]
                    if len(direct):
                        for ui, vi, vr, rv, fv, tv in zip(
                            t2.u_idx[direct].tolist(),
                            t2.v_idx[direct].tolist(),
                            t2.vr[direct].tolist(),
                            t2.rv[direct].tolist(),
                            t2.fv[direct].tolist(),
                            t2.tv[direct].tolist(),
                        ):
                            cost = (
                                (rv if rv >= FLIGHT_TIME_CELLS * tv else FLIGHT_TIME_CELLS * tv)
                                + FLIGHT_COST
                                + LONG_DROP_COST
                                + (SPEED_COST * (vr - EASY) if vr > EASY else 0.0)
                            )
                            yield (base_rim_nodes[ui], base_land_nodes[vi], cost, vr, vr, fv, b_name, tv)
                    recheck = np.nonzero(clean_grp & grp_hit)[0]
                    if len(recheck):
                        done_zk = -1
                        for zk_v, ui, vi, vr, rv, fv, tv in zip(
                            t2.zkey[recheck].tolist(),
                            t2.u_idx[recheck].tolist(),
                            t2.v_idx[recheck].tolist(),
                            t2.vr[recheck].tolist(),
                            t2.rv[recheck].tolist(),
                            t2.fv[recheck].tolist(),
                            t2.tv[recheck].tolist(),
                        ):
                            if zk_v == done_zk:
                                continue
                            u_node = base_rim_nodes[ui]
                            v_node = base_land_nodes[vi]
                            if arc_clear(
                                (u_node[0] + 0.5) * CELL, base_rim_y[ui], (u_node[1] + 0.5) * CELL,
                                (v_node[0] + 0.5) * CELL, base_land_y[vi], (v_node[1] + 0.5) * CELL,
                                vr, tv, b_name, switch_get(v_node),
                            ):
                                cost = (
                                    (rv if rv >= FLIGHT_TIME_CELLS * tv else FLIGHT_TIME_CELLS * tv)
                                    + FLIGHT_COST
                                    + LONG_DROP_COST
                                    + (SPEED_COST * (vr - EASY) if vr > EASY else 0.0)
                                )
                                yield (u_node, v_node, cost, vr, vr, fv, b_name, tv)
                                done_zk = zk_v
            if added_out[b_idx]:
                yield from added_out[b_idx]
            if dzone_out[b_idx]:
                yield from dzone_out[b_idx]

    def _lift(
        self,
        fan: FanField,
        *,
        all_fans: Sequence[FanField] = (),
        collect: list[tuple[Node, Node, float, int, Lift]] | None = None,
    ) -> None:
        """Link supports in a fan's air column to near ledges, damped glide targets, and sibling fans."""
        layers = self.ground.layers
        x, z = ((fan.low[axis] + fan.high[axis]) / 2 for axis in (0, 2))
        fi, fj = math.floor(x / CELL), math.floor(z / CELL)
        fx0, fx1 = fan.low[0], fan.high[0]
        fz0, fz1 = fan.low[2], fan.high[2]
        x0, x1 = fx0 - BALL_UP, fx1 + BALL_UP
        z0, z1 = fz0 - BALL_UP, fz1 + BALL_UP
        hx, hz = 0.5 * (fx1 - fx0) + BALL_UP, 0.5 * (fz1 - fz0) + BALL_UP
        open_kind = self.kind(('lift',))
        feet: list[tuple[Node, float, int]] = []
        for i in range(math.floor(x0 / CELL), math.floor(x1 / CELL) + 1):
            for j in range(math.floor(z0 / CELL), math.floor(z1 / CELL) + 1):
                if not (x0 <= centre(i) <= x1 and z0 <= centre(j) <= z1):
                    continue
                for k, h in enumerate(layers.get((i, j), ())):
                    if fan.low[1] - 2 * BALL_UP <= h <= fan.high[1]:
                        foot = (i, j, k)
                        blocker = self.in_way.get(foot) or self.on_top.get(foot)
                        fkind = (
                            self.kind(('blocked lift', part_kind(blocker)))
                            if _is_fan_blocker(blocker)
                            else open_kind
                        )
                        feet.append((foot, h, fkind))
        if not feet:
            return
        ceiling = fan.high[1] + LIFT_COAST
        emitted: set[tuple[Node, Node]] = set()

        def emit(land: Node, foot: Node, cost: float, fkind: int, lift: Lift) -> None:
            edge = (foot, land)
            if edge in emitted:
                return
            emitted.add(edge)
            self.lifts[land].append((foot, cost, fkind))
            if collect is not None:
                collect.append((land, foot, cost, fkind, lift))
            old_cost = self._lift_costs.get(edge)
            if old_cost is None or cost < old_cost:
                self.lift_conditions[edge] = lift
                self._lift_costs[edge] = cost

        min_foot_h = min(fh for _, fh, _ in feet)
        # 1) Dense near-range rising landings (excluding only the strict air shaft [low, high]).
        for di in range(-LIFT_REACH, LIFT_REACH + 1):
            for dj in range(-LIFT_REACH, LIFT_REACH + 1):
                i, j = fi + di, fj + dj
                cx, cz = centre(i), centre(j)
                if fx0 <= cx <= fx1 and fz0 <= cz <= fz1:
                    continue
                hs = layers.get((i, j))
                if not hs:
                    continue
                dx, dz = cx - x, cz - z
                dist = math.hypot(dx, dz)
                cost = LIFT_COST + dist
                need = _fan_glide_drop(dx, dz, hx, hz)
                for k, h in enumerate(hs):
                    if h + BALL_UP >= ceiling or h - min_foot_h < LIFT_RISE:
                        continue
                    land = (i, j, k)
                    base_y = h + BALL_UP
                    if need > (ceiling - base_y) + SAG:
                        continue
                    top_cap = fan.high[1] - 0.5
                    min_y = (
                        min(ceiling - 0.1, base_y)
                        if base_y >= top_cap
                        else min(top_cap, base_y + need)
                    )
                    if dist > 5.5 and not _fan_path_clear(self.ground, x, z, min_y, cx, cz, base_y):
                        continue
                    lift = Lift(x, z, min_y, ceiling)
                    for foot, height, fkind in feet:
                        if h - height >= LIFT_RISE:
                            emit(land, foot, cost, fkind, lift)

        rep_feet = _representative_feet(feet, x, z)

        # 2) Inter-fan horizontal / stepping / descending air-column chains.
        for other in all_fans:
            if other is fan:
                continue
            ox = 0.5 * (other.low[0] + other.high[0])
            oz = 0.5 * (other.low[2] + other.high[2])
            dx, dz = ox - x, oz - z
            dist = math.hypot(dx, dz)
            if dist <= 1e-6 or dist > LIFT_MAX_REACH:
                continue
            entry_y = other.low[1] + BALL_UP
            if entry_y >= ceiling:
                continue
            ohx = 0.5 * (other.high[0] - other.low[0]) + BALL_UP
            ohz = 0.5 * (other.high[2] - other.low[2]) + BALL_UP
            ux, uz = abs(dx) / dist, abs(dz) / dist
            r_entry = min(ohx / max(ux, 1e-9), ohz / max(uz, 1e-9))
            need = _fan_glide_drop(dx, dz, hx, hz, extra_entry=r_entry)
            if need > (ceiling - entry_y) + SAG:
                continue
            ox0, ox1 = other.low[0] - BALL_UP, other.high[0] + BALL_UP
            oz0, oz1 = other.low[2] - BALL_UP, other.high[2] + BALL_UP
            target_foot: Node | None = None
            target_d = math.inf
            for oi in range(math.floor(ox0 / CELL), math.floor(ox1 / CELL) + 1):
                for oj in range(math.floor(oz0 / CELL), math.floor(oz1 / CELL) + 1):
                    ocx, ocz = centre(oi), centre(oj)
                    if not (ox0 <= ocx <= ox1 and oz0 <= ocz <= oz1):
                        continue
                    ohs = layers.get((oi, oj))
                    if not ohs:
                        continue
                    od = (ocx - ox) ** 2 + (ocz - oz) ** 2
                    for ok, oh in enumerate(ohs):
                        if other.low[1] - 2 * BALL_UP <= oh <= other.high[1]:
                            cand = (oi, oj, ok)
                            if od < target_d or (od == target_d and (target_foot is None or cand < target_foot)):
                                target_d = od
                                target_foot = cand
            if target_foot is None:
                continue
            # Leave while rising past the top of the fan column so Paper carries upward vy
            # across the gap instead of stalling inside the fan waiting for unhoverable ceiling.
            comfort_y = min(fan.high[1] - 1.0, other.high[1] - 1.0)
            top_cap = fan.high[1] - 0.5
            want_y = max(entry_y + need + 1.5, comfort_y)
            min_y = (
                min(ceiling - 0.1, entry_y)
                if entry_y >= top_cap
                else min(top_cap, want_y)
            )
            if not _fan_path_clear(self.ground, x, z, min_y, ox, oz, entry_y):
                continue
            cost = LIFT_COST + dist + LIFT_GLIDE_COST
            lift = Lift(x, z, min_y, ceiling)
            for foot, _, fkind in rep_feet:
                if foot != target_foot:
                    emit(target_foot, foot, cost, fkind, lift)

        # 3) Bucketed extended-range and level/descending Paper glides (bounded edge count).
        buckets: dict[tuple[int, int, int], tuple[float, Node, float, float, float, float]] = {}
        max_r_sq = LIFT_MAX_REACH * LIFT_MAX_REACH
        min_flat_sq = LIFT_MIN_FLAT_DIST * LIFT_MIN_FLAT_DIST
        min_rep_h = min(fh for _, fh, _ in rep_feet)
        max_rep_h = max(fh for _, fh, _ in rep_feet)
        for di in range(-LIFT_MAX_REACH, LIFT_MAX_REACH + 1):
            i = fi + di
            cx = centre(i)
            dx = cx - x
            dx_sq = dx * dx
            if dx_sq > max_r_sq:
                continue
            near_i = -LIFT_REACH <= di <= LIFT_REACH
            bi = i // LIFT_BUCKET_CELL
            for dj in range(-LIFT_MAX_REACH, LIFT_MAX_REACH + 1):
                j = fj + dj
                hs = layers.get((i, j))
                if not hs:
                    continue
                cz = centre(j)
                if fx0 <= cx <= fx1 and fz0 <= cz <= fz1:
                    continue
                dz = cz - z
                d_sq = dx_sq + dz * dz
                if d_sq > max_r_sq:
                    continue
                in_near = near_i and -LIFT_REACH <= dj <= LIFT_REACH
                if in_near and d_sq < min_flat_sq:
                    continue
                dist = math.sqrt(d_sq)
                need: float | None = None
                bj = j // LIFT_BUCKET_CELL
                for k, h in enumerate(hs):
                    if h + BALL_UP >= ceiling:
                        continue
                    if in_near and h - max_rep_h >= LIFT_RISE:
                        continue
                    if not in_near and h - min_rep_h < LIFT_RISE and d_sq < min_flat_sq:
                        continue
                    if need is None:
                        need = _fan_glide_drop(dx, dz, hx, hz)
                    if need > (ceiling - (h + BALL_UP)) + SAG:
                        continue
                    bkey = (bi, bj, round(h * 0.5))
                    cur = buckets.get(bkey)
                    cand_node = (i, j, k)
                    if cur is None or dist < cur[0] or (dist == cur[0] and cand_node < cur[1]):
                        buckets[bkey] = (dist, cand_node, cx, cz, h, need)
        top_cap = fan.high[1] - 0.5
        for dist, land, cx, cz, h, need in buckets.values():
            base_y = h + BALL_UP
            min_y = (
                min(ceiling - 0.1, base_y)
                if base_y >= top_cap
                else min(top_cap, base_y + need)
            )
            if not _fan_path_clear(self.ground, x, z, min_y, cx, cz, base_y):
                continue
            cost = LIFT_COST + dist + LIFT_GLIDE_COST
            lift = Lift(x, z, min_y, ceiling)
            for foot, height, fkind in rep_feet:
                if h - height < LIFT_RISE and dist < LIFT_MIN_FLAT_DIST:
                    continue
                emit(land, foot, cost, fkind, lift)


@dataclass(slots=True)
class _CsrData:
    """Static 3-ball backward CSR adjacency for fast scipy Dijkstra settles."""

    size: int
    indptr: np.ndarray  # int32, shape (size + 1,)
    indices: np.ndarray  # int32, shape (E,)
    base_len: np.ndarray  # float64, shape (E,)
    edge_kb: np.ndarray  # int32, shape (E,), kind * 3 + before
    edge_sb: np.ndarray  # int32, shape (E,), 0 if same spot else spot_id * 3 + before
    spot_to_id: dict[tuple[int, int, int], int]
    _base_weights_cache: tuple[bytes, np.ndarray] | None = None
    _sb_index_cache: tuple[np.ndarray, np.ndarray] | None = None
    _fwd_transpose_cache: tuple[np.ndarray, np.ndarray, np.ndarray] | None = None
    _weights_buf: np.ndarray | None = None
    _hard_hits: int = 0

    def ensure_fwd_transpose(self) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
        """Exact forward CSR structure `(indptr, indices, edge_order)` preserving parallel edges."""
        cached = self._fwd_transpose_cache
        if cached is not None:
            return cached
        e_count = len(self.indices)
        if e_count == 0:
            cached = (
                np.zeros(self.size + 1, dtype=np.int32),
                np.zeros(0, dtype=np.int32),
                np.zeros(0, dtype=np.int32),
            )
            self._fwd_transpose_cache = cached
            return cached
        eid = np.arange(1, e_count + 1, dtype=np.int32)
        csc = _csr_matrix(
            (eid, self.indices, self.indptr), shape=(self.size, self.size), copy=False,
        ).tocsc()
        order = csc.data - 1
        if len(order) != e_count:
            order = np.argsort(self.indices, kind='stable').astype(np.int32)
            rows_all = np.repeat(np.arange(self.size, dtype=np.int32), np.diff(self.indptr))
            counts = np.bincount(self.indices[order], minlength=self.size).astype(np.int32)
            fwd_indptr = np.empty(self.size + 1, dtype=np.int32)
            fwd_indptr[0] = 0
            np.cumsum(counts, out=fwd_indptr[1:])
            fwd_indices = rows_all[order]
        else:
            fwd_indptr = csc.indptr
            fwd_indices = csc.indices
        cached = (fwd_indptr, fwd_indices, order)
        self._fwd_transpose_cache = cached
        return cached

    def ensure_sb_index(self) -> tuple[np.ndarray, np.ndarray]:
        """Sparse inverted index mapping edge_sb id -> CSR edge offsets."""
        cached = self._sb_index_cache
        if cached is not None:
            return cached
        nz = np.nonzero(self.edge_sb)[0].astype(np.int32)
        n_sb = (len(self.spot_to_id) + 1) * 3
        if len(nz) == 0:
            cached = (np.zeros(n_sb + 1, dtype=np.int32), nz)
        else:
            sb_nz = self.edge_sb[nz]
            order = np.argsort(sb_nz, kind='mergesort')
            sorted_edges = nz[order]
            counts = np.bincount(sb_nz, minlength=n_sb).astype(np.int32)
            indptr = np.empty(n_sb + 1, dtype=np.int32)
            indptr[0] = 0
            np.cumsum(counts, out=indptr[1:])
            cached = (indptr, sorted_edges)
        self._sb_index_cache = cached
        return cached


def _pack_nid_csr_rows(
    idx: _WaysIndex,
    nids: list[int] | set[int],
    spot_to_id: dict[tuple[int, int, int], int],
    *,
    allow_new_spots: bool = True,
) -> dict[int, list[tuple[int, float, int, int]]]:
    """Build 3-ball CSR rows for a subset of node IDs."""
    switch_bidx = idx.switch_bidx
    trap_nids = idx.trap_nids
    back_adj = idx.back_adj
    lift_adj = idx.lift_adj
    has_lifts = idx.has_lifts
    spots = idx.spots
    switch_cost = SWITCH_COST
    trap_cost = TRAP_TRAFO_COST
    row_edges: dict[int, list[tuple[int, float, int, int]]] = {}
    for nid in nids:
        sw = switch_bidx[nid]
        node_sw_cost = trap_cost if (sw >= 0 and nid in trap_nids) else switch_cost
        steps = back_adj[nid]
        lifted = lift_adj[nid] if has_lifts else ()
        into = spots[nid]
        into_id = spot_to_id.get(into)
        if into_id is None and allow_new_spots:
            into_id = len(spot_to_id) + 1
            spot_to_id[into] = into_id
        for bidx in range(3):
            sidx = nid * 3 + bidx
            if sw >= 0:
                if sw != bidx:
                    row_edges[sidx] = []
                    continue
                came_as = _CAME_ALL
            else:
                came_as = (bidx,)
            edges_out: list[tuple[int, float, int, int]] = []
            for before in came_as:
                switched = node_sw_cost if before != bidx else 0.0
                sb_val = into_id * 3 + before if into_id else 0
                if steps:
                    for pid, length, kind, psw in steps:
                        if psw >= 0 and psw != before:
                            continue
                        sb = 0 if spots[pid] == into else sb_val
                        edges_out.append((pid * 3 + before, length + switched, kind * 3 + before, sb))
                if before == _PAPER_LEX and lifted:
                    for pid, length, kind, psw in lifted:
                        if psw >= 0 and psw != before:
                            continue
                        sb = 0 if spots[pid] == into else sb_val
                        edges_out.append((pid * 3 + before, length + switched, kind * 3 + before, sb))
            row_edges[sidx] = edges_out
    return row_edges


def _splice_csr(
    base_csr: _CsrData,
    new_size: int,
    row_edges: dict[int, list[tuple[int, float, int, int]]],
    spot_to_id: dict[tuple[int, int, int], int],
    *,
    replace: bool,
) -> _CsrData:
    """Copy base_csr while replacing or appending edges for the specified rows."""
    old_size = base_csr.size
    old_indptr = base_csr.indptr
    old_counts_l = np.diff(old_indptr).tolist()
    if new_size > old_size:
        old_counts_l.extend([0] * (new_size - old_size))
    sorted_rows = sorted(row_edges)
    if replace:
        for r in sorted_rows:
            old_counts_l[r] = len(row_edges[r])
    else:
        for r in sorted_rows:
            old_counts_l[r] += len(row_edges[r])
    new_indptr = np.empty(new_size + 1, dtype=np.int32)
    new_indptr[0] = 0
    np.cumsum(np.asarray(old_counts_l, dtype=np.int32), out=new_indptr[1:])
    total_e = int(new_indptr[-1])
    new_indices = np.empty(total_e, dtype=np.int32)
    new_base_len = np.empty(total_e, dtype=np.float64)
    new_edge_kb = np.empty(total_e, dtype=np.int32)
    new_edge_sb = np.empty(total_e, dtype=np.int32)

    b_indices = base_csr.indices
    b_len = base_csr.base_len
    b_kb = base_csr.edge_kb
    b_sb = base_csr.edge_sb
    old_indptr_l = old_indptr.tolist()
    new_indptr_l = new_indptr.tolist()

    cur_row = 0
    ins_pos: list[tuple[int, int]] = []
    ins_idx: list[int] = []
    ins_len: list[float] = []
    ins_kb: list[int] = []
    ins_sb: list[int] = []
    for r in sorted_rows:
        if r > cur_row and cur_row < old_size:
            end_copy = r if r < old_size else old_size
            s0 = old_indptr_l[cur_row]
            s1 = old_indptr_l[end_copy]
            n = s1 - s0
            if n > 0:
                d0 = new_indptr_l[cur_row]
                d1 = d0 + n
                new_indices[d0:d1] = b_indices[s0:s1]
                new_base_len[d0:d1] = b_len[s0:s1]
                new_edge_kb[d0:d1] = b_kb[s0:s1]
                new_edge_sb[d0:d1] = b_sb[s0:s1]
        d = new_indptr_l[r]
        if not replace and r < old_size:
            s0 = old_indptr_l[r]
            s1 = old_indptr_l[r + 1]
            n = s1 - s0
            if n > 0:
                d1 = d + n
                new_indices[d:d1] = b_indices[s0:s1]
                new_base_len[d:d1] = b_len[s0:s1]
                new_edge_kb[d:d1] = b_kb[s0:s1]
                new_edge_sb[d:d1] = b_sb[s0:s1]
                d = d1
        re_list = row_edges[r]
        if re_list:
            m = len(re_list)
            if ins_pos and ins_pos[-1][0] + ins_pos[-1][1] == d:
                ins_pos[-1] = (ins_pos[-1][0], ins_pos[-1][1] + m)
            else:
                ins_pos.append((d, m))
            for psidx, blen, kb, sb in re_list:
                ins_idx.append(psidx)
                ins_len.append(blen)
                ins_kb.append(kb)
                ins_sb.append(sb)
        cur_row = r + 1
    if cur_row < old_size:
        s0 = old_indptr_l[cur_row]
        s1 = old_indptr_l[old_size]
        n = s1 - s0
        if n > 0:
            d0 = new_indptr_l[cur_row]
            d1 = d0 + n
            new_indices[d0:d1] = b_indices[s0:s1]
            new_base_len[d0:d1] = b_len[s0:s1]
            new_edge_kb[d0:d1] = b_kb[s0:s1]
            new_edge_sb[d0:d1] = b_sb[s0:s1]
    if ins_pos:
        a_idx = np.asarray(ins_idx, dtype=np.int32)
        a_len = np.asarray(ins_len, dtype=np.float64)
        a_kb = np.asarray(ins_kb, dtype=np.int32)
        a_sb = np.asarray(ins_sb, dtype=np.int32)
        off = 0
        for d, m in ins_pos:
            d1 = d + m
            o1 = off + m
            new_indices[d:d1] = a_idx[off:o1]
            new_base_len[d:d1] = a_len[off:o1]
            new_edge_kb[d:d1] = a_kb[off:o1]
            new_edge_sb[d:d1] = a_sb[off:o1]
            off = o1
    return _CsrData(
        size=new_size,
        indptr=new_indptr,
        indices=new_indices,
        base_len=new_base_len,
        edge_kb=new_edge_kb,
        edge_sb=new_edge_sb,
        spot_to_id=spot_to_id,
    )


def _build_csr(idx: _WaysIndex) -> _CsrData:
    """Build the 3-ball static CSR graph from _WaysIndex using vectorized NumPy."""
    v_count = len(idx.id_to_node)
    size = v_count * 3
    spots = idx.spots
    spot_to_id: dict[tuple[int, int, int], int] = {}
    node_spot_id = np.empty(v_count, dtype=np.int32)
    for nid, sp in enumerate(spots):
        sid = spot_to_id.get(sp)
        if sid is None:
            sid = len(spot_to_id) + 1
            spot_to_id[sp] = sid
        node_spot_id[nid] = sid

    switch_bidx = idx.switch_bidx
    sw_arr = np.asarray(switch_bidx, dtype=np.int8)
    back_adj = idx.back_adj
    lift_adj = idx.lift_adj

    # Collect 1-ball non-switch back edges + switch nodes separately.
    u_list: list[int] = []
    v_list: list[int] = []
    w_list: list[float] = []
    k_list: list[int] = []
    switch_nids: list[int] = []
    for nid in range(v_count):
        if switch_bidx[nid] >= 0:
            switch_nids.append(nid)
            continue
        steps = back_adj[nid]
        if steps:
            for pid, length, kind, _ in steps:
                u_list.append(nid)
                v_list.append(pid)
                w_list.append(length)
                k_list.append(kind)

    row_parts: list[np.ndarray] = []
    col_parts: list[np.ndarray] = []
    len_parts: list[np.ndarray] = []
    kb_parts: list[np.ndarray] = []
    sb_parts: list[np.ndarray] = []

    if u_list:
        u_arr = np.asarray(u_list, dtype=np.int32)
        v_arr = np.asarray(v_list, dtype=np.int32)
        w_arr = np.asarray(w_list, dtype=np.float64)
        k3_arr = np.asarray(k_list, dtype=np.int32) * 3
        psw_v = sw_arr[v_arr]
        sp_u = node_spot_id[u_arr]
        sp_v = node_spot_id[v_arr]
        same_sp = sp_u == sp_v
        sp3_u = sp_u * 3
        for bidx in range(3):
            ok = (psw_v < 0) | (psw_v == bidx)
            sb_all = np.where(same_sp, 0, sp3_u + bidx).astype(np.int32)
            if ok.all():
                row_parts.append(u_arr * 3 + bidx)
                col_parts.append(v_arr * 3 + bidx)
                len_parts.append(w_arr)
                kb_parts.append(k3_arr + bidx)
                sb_parts.append(sb_all)
            else:
                row_parts.append(u_arr[ok] * 3 + bidx)
                col_parts.append(v_arr[ok] * 3 + bidx)
                len_parts.append(w_arr[ok])
                kb_parts.append(k3_arr[ok] + bidx)
                sb_parts.append(sb_all[ok])

    if idx.has_lifts:
        lu: list[int] = []
        lv: list[int] = []
        lw: list[float] = []
        lk: list[int] = []
        for nid in range(v_count):
            if switch_bidx[nid] >= 0:
                continue
            lifted = lift_adj[nid]
            if lifted:
                for pid, length, kind, psw in lifted:
                    if psw < 0 or psw == _PAPER_LEX:
                        lu.append(nid)
                        lv.append(pid)
                        lw.append(length)
                        lk.append(kind)
        if lu:
            lu_arr = np.asarray(lu, dtype=np.int32)
            lv_arr = np.asarray(lv, dtype=np.int32)
            sp_u = node_spot_id[lu_arr]
            sp_v = node_spot_id[lv_arr]
            row_parts.append(lu_arr * 3)
            col_parts.append(lv_arr * 3)
            len_parts.append(np.asarray(lw, dtype=np.float64))
            kb_parts.append(np.asarray(lk, dtype=np.int32) * 3)
            sb_parts.append(np.where(sp_u == sp_v, 0, sp_u * 3).astype(np.int32))

    if switch_nids:
        sw_rows = _pack_nid_csr_rows(idx, switch_nids, spot_to_id, allow_new_spots=False)
        sr: list[int] = []
        sc: list[int] = []
        sl: list[float] = []
        skb: list[int] = []
        ssb: list[int] = []
        for sidx, edges in sw_rows.items():
            for psidx, blen, kb, sb in edges:
                sr.append(sidx)
                sc.append(psidx)
                sl.append(blen)
                skb.append(kb)
                ssb.append(sb)
        if sr:
            row_parts.append(np.asarray(sr, dtype=np.int32))
            col_parts.append(np.asarray(sc, dtype=np.int32))
            len_parts.append(np.asarray(sl, dtype=np.float64))
            kb_parts.append(np.asarray(skb, dtype=np.int32))
            sb_parts.append(np.asarray(ssb, dtype=np.int32))

    if not row_parts:
        return _CsrData(
            size=size,
            indptr=np.zeros(size + 1, dtype=np.int32),
            indices=np.zeros(0, dtype=np.int32),
            base_len=np.zeros(0, dtype=np.float64),
            edge_kb=np.zeros(0, dtype=np.int32),
            edge_sb=np.zeros(0, dtype=np.int32),
            spot_to_id=spot_to_id,
        )

    rows_all = np.concatenate(row_parts)
    cols_all = np.concatenate(col_parts)
    lens_all = np.concatenate(len_parts)
    kb_all = np.concatenate(kb_parts)
    sb_all = np.concatenate(sb_parts)
    order = np.argsort(rows_all, kind='stable')
    rows_sorted = rows_all[order]
    counts = np.bincount(rows_sorted, minlength=size).astype(np.int32)
    indptr = np.empty(size + 1, dtype=np.int32)
    indptr[0] = 0
    np.cumsum(counts, out=indptr[1:])
    return _CsrData(
        size=size,
        indptr=indptr,
        indices=cols_all[order],
        base_len=lens_all[order],
        edge_kb=kb_all[order],
        edge_sb=sb_all[order],
        spot_to_id=spot_to_id,
    )


def _patch_csr_for_nids(base_csr: _CsrData, idx: _WaysIndex, changed_nids: set[int]) -> _CsrData:
    """Incrementally patch base_csr for node IDs modified or added by with_parts."""
    new_size = len(idx.id_to_node) * 3
    spot_to_id = base_csr.spot_to_id
    # Copy spot_to_id only if a changed/new node introduces a previously unseen spot.
    copied_spots = False
    for nid in changed_nids:
        if idx.spots[nid] not in spot_to_id:
            if not copied_spots:
                spot_to_id = dict(spot_to_id)
                copied_spots = True
            spot_to_id[idx.spots[nid]] = len(spot_to_id) + 1
    row_edges = _pack_nid_csr_rows(idx, changed_nids, spot_to_id, allow_new_spots=False)
    return _splice_csr(base_csr, new_size, row_edges, spot_to_id, replace=True)


def _patch_fwd_adj(
    parent_fwd: list[tuple[tuple[int, bool, int], ...]],
    parent_idx: _WaysIndex,
    new_idx: _WaysIndex,
    changed_back_nids: set[int],
    changed_lift_nids: set[int],
) -> list[tuple[tuple[int, bool, int], ...]]:
    """Incrementally update parent's forward adjacency for nodes changed by with_parts."""
    old_v = len(parent_fwd)
    new_v = len(new_idx.id_to_node)
    fwd: list = list(parent_fwd)
    if new_v > old_v:
        fwd.extend([()] * (new_v - old_v))
    dirty: dict[int, list[tuple[int, bool, int]]] = {}

    def mutable(pid: int) -> list[tuple[int, bool, int]]:
        lst = dirty.get(pid)
        if lst is None:
            lst = [
                e for e in fwd[pid]
                if not ((not e[1] and e[0] in changed_back_nids)
                        or (e[1] and e[0] in changed_lift_nids))
            ]
            dirty[pid] = lst
        return lst

    p_back = parent_idx.back_adj
    for t in changed_back_nids:
        if t < old_v:
            for pid, _, _, _ in p_back[t]:
                mutable(pid)
    if changed_lift_nids and parent_idx.has_lifts:
        p_lift = parent_idx.lift_adj
        for t in changed_lift_nids:
            if t < old_v:
                for pid, _, _, _ in p_lift[t]:
                    mutable(pid)

    n_back = new_idx.back_adj
    for t in changed_back_nids:
        for pid, _, kind, _ in n_back[t]:
            mutable(pid).append((t, False, kind))
    if changed_lift_nids and new_idx.has_lifts:
        n_lift = new_idx.lift_adj
        for t in changed_lift_nids:
            for pid, _, kind, _ in n_lift[t]:
                mutable(pid).append((t, True, kind))

    for pid, lst in dirty.items():
        fwd[pid] = tuple(lst)
    return fwd


@dataclass(slots=True)
class _WaysIndex:
    """Dense integer-indexed static adjacency for fast Guide Dijkstra settles."""

    id_to_node: list[Node]
    node_to_id: dict[Node, int]
    switch_bidx: list[int]
    places: list[Point3]
    spots: list[tuple[int, int, int]]
    back_adj: list[tuple[tuple[int, float, int, int], ...]]
    lift_adj: list[tuple[tuple[int, float, int, int], ...]]
    has_lifts: bool
    trap_nids: frozenset[int] = frozenset()
    _fwd_cache: list[tuple[tuple[int, bool, int], ...]] | None = None
    _fwd_patch: tuple[_WaysIndex, set[int], set[int]] | None = None
    _csr_cache: _CsrData | None = None
    _places_arr_cache: np.ndarray | None = None
    _geo_csr_cache: tuple[np.ndarray, np.ndarray, np.ndarray] | None = None
    _default_dp_cache: tuple[int, object, np.ndarray] | None = None
    _fwd_fin_cache: tuple[int, object] | None = None
    _fwd_graph_cache: dict[
        tuple[int, float],
        tuple[object, tuple[list[float], list[float], list[float]]],
    ] | None = None
    _fwd_tree_cache: dict[tuple[int, float, int], ForwardTree] | None = None
    _is_rim_cache: np.ndarray | None = None

    def ensure_geo_csr(self) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
        """Cached 1-ball backward CSR (indptr, indices, 3D Euclidean weights) for min_distance."""
        cached = self._geo_csr_cache
        if cached is not None:
            return cached
        v_count = len(self.id_to_node)
        places_arr = self.ensure_places_arr()
        back_adj = self.back_adj
        lift_adj = self.lift_adj
        has_lifts = self.has_lifts
        counts = np.empty(v_count, dtype=np.int32)
        if has_lifts:
            for nid in range(v_count):
                counts[nid] = len(back_adj[nid]) + len(lift_adj[nid])
        else:
            for nid in range(v_count):
                counts[nid] = len(back_adj[nid])
        indptr = np.empty(v_count + 1, dtype=np.int32)
        indptr[0] = 0
        np.cumsum(counts, out=indptr[1:])
        total_e = int(indptr[-1])
        if total_e == 0:
            cached = (indptr, np.zeros(0, dtype=np.int32), np.zeros(0, dtype=np.float64))
            self._geo_csr_cache = cached
            return cached
        u_arr = np.repeat(np.arange(v_count, dtype=np.int32), counts)
        v_list: list[int] = []
        if has_lifts:
            for nid in range(v_count):
                steps = back_adj[nid]
                if steps:
                    v_list.extend(e[0] for e in steps)
                lifted = lift_adj[nid]
                if lifted:
                    v_list.extend(e[0] for e in lifted)
        else:
            for steps in back_adj:
                if steps:
                    v_list.extend(e[0] for e in steps)
        v_arr = np.asarray(v_list, dtype=np.int32)
        diff = places_arr[u_arr] - places_arr[v_arr]
        w_arr = np.sqrt((diff * diff).sum(axis=1))
        cached = (indptr, v_arr, w_arr)
        self._geo_csr_cache = cached
        return cached

    def ensure_fwd_adj(self) -> list[tuple[tuple[int, bool, int], ...]]:
        cached = self._fwd_cache
        if cached is not None:
            return cached
        patch = self._fwd_patch
        if patch is not None:
            parent_idx, changed_back_nids, changed_lift_nids = patch
            self._fwd_patch = None
            if parent_idx._fwd_cache is not None:
                cached = _patch_fwd_adj(
                    parent_idx._fwd_cache, parent_idx, self, changed_back_nids, changed_lift_nids,
                )
                self._fwd_cache = cached
                return cached
        v_count = len(self.id_to_node)
        fwd_lists: list[list[tuple[int, bool, int]]] = [[] for _ in range(v_count)]
        for nid, edges in enumerate(self.back_adj):
            if edges:
                for pid, _, kind, _ in edges:
                    fwd_lists[pid].append((nid, False, kind))
        if self.has_lifts:
            for nid, edges in enumerate(self.lift_adj):
                if edges:
                    for pid, _, kind, _ in edges:
                        fwd_lists[pid].append((nid, True, kind))
        cached = [tuple(lst) if lst else () for lst in fwd_lists]
        self._fwd_cache = cached
        return cached

    def ensure_csr(self) -> _CsrData:
        cached = self._csr_cache
        if cached is None:
            cached = _build_csr(self)
            self._csr_cache = cached
        return cached

    def ensure_places_arr(self) -> np.ndarray:
        cached = self._places_arr_cache
        if cached is None:
            cached = np.asarray(self.places, dtype=np.float64)
            self._places_arr_cache = cached
        return cached

    def ensure_is_rim(self, rim: set[Node]) -> np.ndarray:
        cached = self._is_rim_cache
        if cached is None:
            v_count = len(self.id_to_node)
            arr = np.zeros(v_count, dtype=bool)
            node_to_id = self.node_to_id
            for rnode in rim:
                rnid = node_to_id.get(rnode)
                if rnid is not None:
                    arr[rnid] = True
            self._is_rim_cache = arr
            cached = arr
        return cached

    def ensure_default_dp_graph(self, ways: Ways) -> tuple[object, np.ndarray]:
        """Cached static 3-ball backward CSR graph with default Book() and DOUBT weights."""
        n_kinds = len(ways.kinds)
        cached = self._default_dp_cache
        if cached is not None and cached[0] == n_kinds:
            return cached[1], cached[2]
        csr = self.ensure_csr()
        price_by_bidx = _default_price_by_bidx(ways, DOUBT)
        price_flat = np.asarray(price_by_bidx, dtype=np.float64).T.ravel()
        pkey = price_flat.tobytes()
        bw_cache = csr._base_weights_cache
        if bw_cache is not None and bw_cache[0] == pkey:
            base_w = bw_cache[1]
        else:
            base_w = csr.base_len + price_flat[csr.edge_kb]
            csr._base_weights_cache = (pkey, base_w)
        graph = _csr_matrix((base_w, csr.indices, csr.indptr), shape=(csr.size, csr.size), copy=False)
        self._default_dp_cache = (n_kinds, graph, base_w)
        return graph, base_w

    def ensure_fwd_graph(
        self, ways: Ways, flight_doubt: float,
    ) -> tuple[object, tuple[list[float], list[float], list[float]]]:
        """Cached static 3-ball forward CSR graph (preserving parallel edges) for default Book()."""
        key = (len(ways.kinds), flight_doubt)
        cache = self._fwd_graph_cache
        if cache is None:
            cache = {}
            self._fwd_graph_cache = cache
        cached = cache.get(key)
        if cached is not None:
            return cached
        csr = self.ensure_csr()
        price_by_bidx = _default_price_by_bidx(ways, flight_doubt)
        price_flat = np.asarray(price_by_bidx, dtype=np.float64).T.ravel()
        pkey = price_flat.tobytes()
        bw_cache = csr._base_weights_cache
        if bw_cache is not None and bw_cache[0] == pkey:
            base_w = bw_cache[1]
        else:
            base_w = csr.base_len + price_flat[csr.edge_kb]
            csr._base_weights_cache = (pkey, base_w)
        fwd_indptr, fwd_indices, order = csr.ensure_fwd_transpose()
        fwd_w = base_w[order] if len(order) else np.zeros(0, dtype=np.float64)
        fwd_graph = _csr_matrix(
            (fwd_w, fwd_indices, fwd_indptr), shape=(csr.size, csr.size), copy=False,
        )
        res = (fwd_graph, price_by_bidx)
        if len(cache) >= 8:
            del cache[next(iter(cache))]
        cache[key] = res
        return res

    def ensure_fwd_fin_csr(self, ways: Ways) -> object:
        """Cached transposed CSR of finite-weight static 3-ball edges for C-level forward BFS."""
        n_kinds = len(ways.kinds)
        cached = self._fwd_fin_cache
        if cached is not None and cached[0] == n_kinds:
            return cached[1]
        _, base_w = self.ensure_default_dp_graph(ways)
        csr = self.ensure_csr()
        fin = np.isfinite(base_w)
        if np.all(fin):
            bwd_unit = _csr_matrix(
                (np.ones(len(csr.indices), dtype=np.int8), csr.indices, csr.indptr),
                shape=(csr.size, csr.size),
                copy=False,
            )
        else:
            bwd_unit = _csr_matrix(
                (fin.astype(np.int8), csr.indices.copy(), csr.indptr.copy()),
                shape=(csr.size, csr.size),
                copy=False,
            )
            bwd_unit.eliminate_zeros()
        fwd_fin = bwd_unit.T.tocsr()
        self._fwd_fin_cache = (n_kinds, fwd_fin)
        return fwd_fin


def _default_price_by_bidx(
    ways: Ways, flight_doubt: float,
) -> tuple[list[float], list[float], list[float]]:
    """Static per-kind edge prices for default Book() and a given flight_doubt."""
    default_book = Book()
    price = {
        ball: [
            (BLOCKED_LAUNCH_COST if kind[0] == 'blocked launch' and ball != 'Stone' else 0.0)
            + (BLOCKED_LAUNCH_COST if kind[0] == 'blocked lift' else 0.0)
            + (mechanism_step_penalty(kind[0], kind[1], ball)
               if kind[0] in ('ride', 'push') and len(kind) >= 2 else 0.0)
            + (GRADE_COST if kind[0] == 'grade' and kind[1] > GRADE_LIMITS[ball] else 0.0)
            + (STONE_CLIMB_COST if ways.momentum and ball == 'Stone'
               and kind[0] in ('climb', 'steep roll') else 0.0)
            + default_book.price(
                ball, kind,
                _flight_doubt(ball, kind[1], flight_doubt) if kind[0] == 'flight' else 0.0,
            )
            if _flight_allowed(ball, kind) else math.inf
            for kind in ways.kinds
        ]
        for ball in BALLS
    }
    return (price['Paper'], price['Stone'], price['Wood'])


@dataclass(slots=True)
class ForwardTree:
    """Single-source forward shortest-path tree for multi-target 0-break Guide queries."""

    ways: Ways
    idx: _WaysIndex
    origin_sidx: int
    dist: np.ndarray
    pred: np.ndarray
    price_by_bidx: tuple[list[float], list[float], list[float]]

    def _goal_sidx(
        self,
        goal: Point3,
        *,
        goal_ball: str | None = None,
        goal_balls: frozenset[str] | None = None,
    ) -> tuple[int, float]:
        goal_node = nearest(self.ways.ground, goal, 30)
        if goal_node is None:
            return -1, math.inf
        goal_id = self.idx.node_to_id.get(goal_node)
        if goal_id is None:
            return -1, math.inf
        goal_sw = self.idx.switch_bidx[goal_id]
        best_sidx = -1
        best_d = math.inf
        dist = self.dist
        for bidx, ball in enumerate(_BALL_LEX):
            if (
                (goal_ball is None or goal_ball == ball)
                and (goal_balls is None or ball in goal_balls)
                and (goal_sw < 0 or goal_sw == bidx)
            ):
                sidx = goal_id * 3 + bidx
                d = float(dist[sidx])
                if d < best_d:
                    best_d = d
                    best_sidx = sidx
        return best_sidx, best_d

    def cost(
        self,
        goal: Point3,
        *,
        goal_ball: str | None = None,
        goal_balls: frozenset[str] | None = None,
    ) -> float:
        """Exact 0-break shortest-path cost to goal, or math.inf if unreachable without breaks."""
        _, best_d = self._goal_sidx(goal, goal_ball=goal_ball, goal_balls=goal_balls)
        return best_d

    def steps_to(
        self,
        goal: Point3,
        *,
        goal_ball: str | None = None,
        goal_balls: frozenset[str] | None = None,
    ) -> list[tuple[Node, Node, str, int]]:
        """Reconstruct `(from_node, to_node, from_ball, kind_idx)` steps matching `Guide.steps`."""
        gsidx, best_d = self._goal_sidx(goal, goal_ball=goal_ball, goal_balls=goal_balls)
        if gsidx < 0 or not math.isfinite(best_d):
            return []
        chain: list[int] = []
        cur = gsidx
        pred = self.pred
        origin_sidx = self.origin_sidx
        while cur != origin_sidx:
            p = int(pred[cur])
            if p < 0:
                return []
            chain.append(cur)
            cur = p
        chain.append(origin_sidx)
        chain.reverse()
        id_to_node = self.idx.id_to_node
        back_adj = self.idx.back_adj
        lift_adj = self.idx.lift_adj
        has_lifts = self.idx.has_lifts
        price_by_bidx = self.price_by_bidx
        steps: list[tuple[Node, Node, str, int]] = []
        for k_i in range(len(chain) - 1):
            s_from = chain[k_i]
            s_to = chain[k_i + 1]
            prior_id = s_from // 3
            before = s_from - prior_id * 3
            nid = s_to // 3
            dear = price_by_bidx[before]
            best_c = math.inf
            best_kind = -1
            for pid, length, kind, _ in back_adj[nid]:
                if pid == prior_id:
                    c = length + dear[kind]
                    if c < best_c:
                        best_c = c
                        best_kind = kind
            if has_lifts and before == _PAPER_LEX:
                for pid, length, kind, _ in lift_adj[nid]:
                    if pid == prior_id:
                        c = length + dear[kind]
                        if c < best_c:
                            best_c = c
                            best_kind = kind
            steps.append((id_to_node[prior_id], id_to_node[nid], _BALL_LEX[before], best_kind))
        return steps


def _guide_sidx(guide: Guide, key: object) -> int:
    """Resolve a (node, ball) tuple into Guide's flat state index, or -1 if invalid."""
    if not isinstance(key, tuple) or len(key) != 2:
        return -1
    idx = guide._index
    if idx is None or len(guide._dist) == 0:
        return -1
    nid = idx.node_to_id.get(key[0])
    if nid is None:
        return -1
    bidx = _BALL_TO_LEX.get(key[1])
    if bidx is None:
        return -1
    return nid * 3 + bidx


class _GuideCostView:
    """Read-only dict-compatible view over Guide's flat settle distance array."""

    __slots__ = ('_guide',)

    def __init__(self, guide: Guide) -> None:
        self._guide = guide

    def __contains__(self, key: object) -> bool:
        sidx = _guide_sidx(self._guide, key)
        return sidx >= 0 and self._guide._dist[sidx] < math.inf

    def __getitem__(self, key: tuple[Node, str]) -> float:
        sidx = _guide_sidx(self._guide, key)
        if sidx >= 0:
            val = self._guide._dist[sidx]
            if val < math.inf:
                return val
        raise KeyError(key)

    def get(self, key: tuple[Node, str], default=None):
        sidx = _guide_sidx(self._guide, key)
        if sidx >= 0:
            val = self._guide._dist[sidx]
            if val < math.inf:
                return val
        return default

    def __iter__(self) -> Iterator[tuple[Node, str]]:
        idx = self._guide._index
        dist = self._guide._dist
        if idx is None or len(dist) == 0:
            return
        id_to_node = idx.id_to_node
        inf = math.inf
        for sidx, val in enumerate(dist):
            if val < inf:
                yield (id_to_node[sidx // 3], _BALL_LEX[sidx % 3])

    def __len__(self) -> int:
        dist = self._guide._dist
        if len(dist) == 0:
            return 0
        inf = math.inf
        return sum(1 for val in dist if val < inf)

    def __bool__(self) -> bool:
        dist = self._guide._dist
        inf = math.inf
        return any(val < inf for val in dist)

    def keys(self):
        return list(self)

    def items(self):
        idx = self._guide._index
        dist = self._guide._dist
        if idx is None or len(dist) == 0:
            return []
        id_to_node = idx.id_to_node
        inf = math.inf
        return [
            ((id_to_node[sidx // 3], _BALL_LEX[sidx % 3]), val)
            for sidx, val in enumerate(dist) if val < inf
        ]

    def values(self):
        inf = math.inf
        return [val for val in self._guide._dist if val < inf]


class _GuideTowardView:
    """Read-only dict-compatible view over Guide's flat predecessor array."""

    __slots__ = ('_guide',)

    def __init__(self, guide: Guide) -> None:
        self._guide = guide

    def __contains__(self, key: object) -> bool:
        sidx = _guide_sidx(self._guide, key)
        return sidx >= 0 and self._guide._prev[sidx] >= 0

    def __getitem__(self, key: tuple[Node, str]) -> tuple[Node, str]:
        sidx = _guide_sidx(self._guide, key)
        if sidx >= 0:
            nxt = self._guide._prev[sidx]
            if nxt >= 0:
                idx = self._guide._index
                assert idx is not None
                return (idx.id_to_node[nxt // 3], _BALL_LEX[nxt % 3])
        raise KeyError(key)

    def get(self, key: tuple[Node, str], default=None):
        sidx = _guide_sidx(self._guide, key)
        if sidx >= 0:
            nxt = self._guide._prev[sidx]
            if nxt >= 0:
                idx = self._guide._index
                assert idx is not None
                return (idx.id_to_node[nxt // 3], _BALL_LEX[nxt % 3])
        return default


class _GuideViaView:
    """Read-only dict-compatible view over Guide's flat edge-kind array."""

    __slots__ = ('_guide',)

    def __init__(self, guide: Guide) -> None:
        self._guide = guide

    def __contains__(self, key: object) -> bool:
        sidx = _guide_sidx(self._guide, key)
        return sidx >= 0 and self._guide._prev[sidx] >= 0

    def __getitem__(self, key: tuple[Node, str]) -> int:
        sidx = _guide_sidx(self._guide, key)
        if sidx >= 0 and self._guide._prev[sidx] >= 0:
            kind = self._guide._edge_kind(sidx)
            if kind >= 0:
                return kind
        raise KeyError(key)


class Guide:
    def __init__(
        self,
        ways: Ways | Terrain,
        goal: Point3,
        fans: list[FanField] = (),
        trafos: dict[str, Point3] | None = None,
        book: Book | None = None,
        *,
        flight_doubt: float = DOUBT,
        goal_ball: str | None = None,
        goal_balls: frozenset[str] | None = None,
    ) -> None:
        self.ways = ways if isinstance(ways, Ways) else Ways(ways, fans, trafos)
        self.book = book or Book()
        self.flight_doubt = flight_doubt
        self.goal_ball = goal_ball
        self.goal_balls = goal_balls
        self.ground, self.goal = self.ways.ground, goal
        self.switch, self.back, self.lifts = self.ways.switch, self.ways.back, self.ways.lifts
        self.goal_node = nearest(self.ground, goal, 30)
        self.unknown: dict[Node, list[tuple[Node, float, int]]] = defaultdict(list)  # breaks
        self.extra: dict[tuple[Node, Node, str], float] = defaultdict(float)
        # what tries came to at each place, with each ball: got past, lost.  A kind of step
        # that fails is dearer everywhere; a place that fails is dearer whatever the step
        # into it, so that the way is taken round it, or with another ball
        self.places: dict[tuple, list[int]] = {}
        self._spots: dict[Node, tuple] = {}
        self._index: _WaysIndex | None = None
        self._dist: list[float] | memoryview = []
        self._prev: list[int] | memoryview = []
        self._dist_arr: np.ndarray | None = None
        self._via_arr: list[int] | None = []
        self._via_cache: dict[int, int] = {}
        self._path_cache: dict[int, list] = {}
        self._trace_by_at: dict[tuple[Point3, str], list | None] = {}
        self._from_cache: dict[tuple[Point3, str], tuple[Node | None, float]] = {}
        self._last_origin_cost: float = math.inf
        self._settled_limit: float = 0.0
        self._settled_book_ver: int = -1
        self._settled_price: tuple[list[float], list[float], list[float]] = ([], [], [])
        self._settled_unknown: dict[int, list[tuple[int, float, int, int]]] | None = None
        self._unknown_csr_cache: tuple[int, _CsrData] | None = None
        self._geo_dist: list[float] | memoryview | None = None
        self._geo_goal_gap: float = 0.0
        self._geo_unknown: int = -1
        self.cost = _GuideCostView(self)
        self.toward = _GuideTowardView(self)
        self.via = _GuideViaView(self)
        self.stale, self.blamed, self.version = True, 0.0, 0
        self.origin: tuple[Node, str] | None = None
        self.tries, self.settled = 0, 0  # the search's tries now, and when costs were worked out

    def _edge_kind(self, sidx: int) -> int:
        """Resolve the winning edge kind for state sidx -> self._prev[sidx]."""
        via_arr = self._via_arr
        if via_arr is not None:
            return via_arr[sidx]
        cached = self._via_cache.get(sidx)
        if cached is not None:
            return cached
        nxt = self._prev[sidx]
        if nxt < 0:
            return -1
        idx = self._index
        assert idx is not None
        prior_id = sidx // 3
        before = sidx - prior_id * 3
        nid = nxt // 3
        dear = self._settled_price[before]
        best_cost = math.inf
        best_kind = -1
        for pid, length, kind, _ in idx.back_adj[nid]:
            if pid == prior_id:
                c = length + dear[kind]
                if c < best_cost:
                    best_cost = c
                    best_kind = kind
        if idx.has_lifts and before == _PAPER_LEX:
            for pid, length, kind, _ in idx.lift_adj[nid]:
                if pid == prior_id:
                    c = length + dear[kind]
                    if c < best_cost:
                        best_cost = c
                        best_kind = kind
        unk = self._settled_unknown.get(nid) if self._settled_unknown else None
        if unk:
            for pid, length, kind, _ in unk:
                if pid == prior_id:
                    c = length + dear[kind]
                    if c < best_cost:
                        best_cost = c
                        best_kind = kind
        self._via_cache[sidx] = best_kind
        return best_kind

    def _settle_scipy(
        self,
        idx: _WaysIndex,
        goal_sidxs: list[int],
        price_by_bidx: tuple[list[float], list[float], list[float]],
        has_hard: bool,
        hard_by_bidx: tuple[dict, dict, dict],
        has_extra: bool,
        extra_id: dict[tuple[int, int, int], float] | None,
        has_unknown: bool,
        unknown_id: dict[int, list[tuple[int, float, int, int]]] | None,
    ) -> None:
        """Fast C-level backward Dijkstra using scipy.sparse.csgraph.dijkstra."""
        base_csr = idx.ensure_csr()
        if has_unknown and unknown_id:
            unk_count = sum(len(v) for v in unknown_id.values())
            cached_u = self._unknown_csr_cache
            if cached_u is not None and cached_u[0] == unk_count and cached_u[1].size == base_csr.size:
                csr = cached_u[1]
            else:
                spot_to_id = base_csr.spot_to_id
                switch_bidx = idx.switch_bidx
                trap_nids = idx.trap_nids
                spots = idx.spots
                switch_cost = SWITCH_COST
                trap_cost = TRAP_TRAFO_COST
                row_edges: dict[int, list[tuple[int, float, int, int]]] = {}
                for nid_, edges in unknown_id.items():
                    sw = switch_bidx[nid_]
                    node_sw_cost = trap_cost if (sw >= 0 and nid_ in trap_nids) else switch_cost
                    into = spots[nid_]
                    into_id = spot_to_id.get(into, 0)
                    for bidx in range(3):
                        if sw >= 0:
                            if sw != bidx:
                                continue
                            came_as = _CAME_ALL
                        else:
                            came_as = (bidx,)
                        sidx = nid_ * 3 + bidx
                        added = row_edges.setdefault(sidx, [])
                        for before in came_as:
                            switched = node_sw_cost if before != bidx else 0.0
                            sb_val = into_id * 3 + before if into_id else 0
                            for pid, length, kind, psw in edges:
                                if psw >= 0 and psw != before:
                                    continue
                                sb = 0 if spots[pid] == into else sb_val
                                added.append((pid * 3 + before, length + switched, kind * 3 + before, sb))
                csr = _splice_csr(base_csr, base_csr.size, row_edges, spot_to_id, replace=False)
                self._unknown_csr_cache = (unk_count, csr)
        else:
            csr = base_csr

        size = csr.size
        if not goal_sidxs:
            self._dist = [math.inf] * size
            self._prev = [-1] * size
            self._dist_arr = None
            self._via_arr = None
            self._via_cache = {}
            self._settled_price = price_by_bidx
            self._settled_unknown = unknown_id if has_unknown else None
            self._settled_limit = math.inf
            self._settled_book_ver = self.book.version
            return

        price_flat = np.asarray(price_by_bidx, dtype=np.float64).T.ravel()
        pkey = price_flat.tobytes()
        bw_cache = csr._base_weights_cache
        if bw_cache is not None and bw_cache[0] == pkey:
            base_w = bw_cache[1]
        else:
            base_w = csr.base_len + price_flat[csr.edge_kb]
            csr._base_weights_cache = (pkey, base_w)
        if not has_hard and not (has_extra and extra_id):
            weights = base_w
        else:
            buf = csr._weights_buf
            if buf is None or len(buf) != len(base_w):
                buf = np.empty_like(base_w)
                csr._weights_buf = buf
            np.copyto(buf, base_w)
            weights = buf
            if has_hard:
                spot_to_id = csr.spot_to_id
                hard_entries: list[tuple[int, float]] = []
                for bidx in range(3):
                    for spot, pen in hard_by_bidx[bidx].items():
                        sid = spot_to_id.get(spot)
                        if sid is not None:
                            hard_entries.append((sid * 3 + bidx, pen))
                csr._hard_hits += 1
                if csr._sb_index_cache is not None or (csr._hard_hits >= 4 and len(hard_entries) <= 256):
                    sb_indptr, sb_edges = csr.ensure_sb_index()
                    for sb_id, pen in hard_entries:
                        p0 = int(sb_indptr[sb_id])
                        p1 = int(sb_indptr[sb_id + 1])
                        if p1 > p0:
                            weights[sb_edges[p0:p1]] += pen
                else:
                    hard_flat = np.zeros((len(spot_to_id) + 1) * 3, dtype=np.float64)
                    for sb_id, pen in hard_entries:
                        hard_flat[sb_id] = pen
                    weights += hard_flat[csr.edge_sb]
            if has_extra and extra_id:
                indptr = csr.indptr
                indices = csr.indices
                switch_bidx = idx.switch_bidx
                for (pid, nid_, before), penalty in extra_id.items():
                    sw = switch_bidx[nid_]
                    sidx = nid_ * 3 + (sw if sw >= 0 else before)
                    psidx = pid * 3 + before
                    s0 = int(indptr[sidx])
                    s1 = int(indptr[sidx + 1])
                    for k in range(s0, s1):
                        if indices[k] == psidx:
                            weights[k] += penalty

        graph = _csr_matrix((weights, csr.indices, csr.indptr), shape=(size, size), copy=False)
        origin_sidx = -1
        if self.origin is not None:
            onid = idx.node_to_id.get(self.origin[0])
            obidx = _BALL_TO_LEX.get(self.origin[1])
            if onid is not None and obidx is not None:
                origin_sidx = onid * 3 + obidx
        use_limit = math.inf
        if origin_sidx >= 0 and math.isfinite(self._last_origin_cost):
            wide0, wide1 = WIDE
            use_limit = max(
                self._last_origin_cost * wide0 + wide1,
                self._last_origin_cost * 1.45 + 220.0,
            )
        dist_arr, pred_arr, _ = _csgraph_dijkstra(
            graph,
            directed=True,
            indices=goal_sidxs,
            return_predecessors=True,
            min_only=True,
            limit=use_limit,
        )
        if origin_sidx >= 0:
            new_c0 = float(dist_arr[origin_sidx])
            if math.isfinite(use_limit):
                wide0, wide1 = WIDE
                if not math.isfinite(new_c0) or new_c0 * wide0 + wide1 > use_limit:
                    dist_arr, pred_arr, _ = _csgraph_dijkstra(
                        graph,
                        directed=True,
                        indices=goal_sidxs,
                        return_predecessors=True,
                        min_only=True,
                    )
                    new_c0 = float(dist_arr[origin_sidx])
                    use_limit = math.inf
            self._last_origin_cost = new_c0
        self._dist_arr = dist_arr
        self._dist = memoryview(dist_arr)
        self._prev = memoryview(pred_arr)
        self._via_arr = None
        self._via_cache = {}
        self._settled_price = price_by_bidx
        self._settled_unknown = unknown_id if has_unknown else None
        self._settled_limit = use_limit
        self._settled_book_ver = self.book.version

    def _settle(self) -> None:
        """The costs to the goal, from it backwards."""
        self.stale = False
        self.settled = self.tries
        self._path_cache.clear()
        self._trace_by_at.clear()
        self._from_cache.clear()
        if self.goal_node is None:
            self._dist, self._prev, self._via_arr, self._dist_arr = [], [], [], None
            self._via_cache = {}
            self._settled_limit = math.inf
            self._settled_book_ver = self.book.version
            return
        idx = self.ways._graph_index()
        self._index = idx
        node_to_id = idx.node_to_id
        goal_id = node_to_id.get(self.goal_node)
        if goal_id is None:
            self._dist, self._prev, self._via_arr, self._dist_arr = [], [], [], None
            self._via_cache = {}
            self._settled_limit = math.inf
            self._settled_book_ver = self.book.version
            return
        # a flight faster than the ball goes by itself is doubted, by how much faster: what
        # gives it the speed (a slope, a pusher) is not known here, but a win shows it
        price = {
            ball: [
                (BLOCKED_LAUNCH_COST if kind[0] == 'blocked launch' and ball != 'Stone' else 0.0)
                + (BLOCKED_LAUNCH_COST if kind[0] == 'blocked lift' else 0.0)
                + (mechanism_step_penalty(kind[0], kind[1], ball)
                   if kind[0] in ('ride', 'push') and len(kind) >= 2 else 0.0)
                + (GRADE_COST if kind[0] == 'grade' and kind[1] > GRADE_LIMITS[ball] else 0.0)
                + (STONE_CLIMB_COST if self.ways.momentum and ball == 'Stone'
                   and kind[0] in ('climb', 'steep roll') else 0.0)
                + self.book.price(
                    ball, kind,
                    _flight_doubt(ball, kind[1], self.flight_doubt)
                    if kind[0] == 'flight' else 0.0,
                )
                if _flight_allowed(ball, kind) else math.inf
                for kind in self.ways.kinds
            ]
            for ball in BALLS
        }
        price_by_bidx = (price['Paper'], price['Stone'], price['Wood'])

        has_hard = False
        hard_by_bidx: tuple[dict, dict, dict] = ({}, {}, {})
        for (spot, ball), (wins, losses) in self.places.items():
            if losses:
                hard_by_bidx[_BALL_TO_LEX[ball]][spot] = min(
                    PLACE_DEAREST, PLACE_COST * losses / (wins + PLACE_TRUST)
                )
                has_hard = True

        has_extra = False
        extra_id: dict[tuple[int, int, int], float] | None = None
        if self.extra:
            extra_map: dict[tuple[int, int, int], float] = {}
            for (prior, node, before_ball), penalty in self.extra.items():
                if penalty:
                    pid = node_to_id.get(prior)
                    nid_ = node_to_id.get(node)
                    if pid is not None and nid_ is not None:
                        extra_map[(pid, nid_, _BALL_TO_LEX[before_ball])] = penalty
            if extra_map:
                has_extra = True
                extra_id = extra_map

        has_unknown = False
        unknown_id: dict[int, list[tuple[int, float, int, int]]] | None = None
        if self.unknown:
            dead = self.ways.dead
            switch_bidx_ = idx.switch_bidx
            unk_map: dict[int, list[tuple[int, float, int, int]]] = {}
            for node, edges in self.unknown.items():
                nid_ = node_to_id.get(node)
                if nid_ is None or not edges:
                    continue
                packed = []
                for prior, length, kind in edges:
                    if prior in dead:
                        continue
                    pid = node_to_id.get(prior)
                    if pid is not None:
                        packed.append((pid, length, kind, switch_bidx_[pid]))
                if packed:
                    unk_map[nid_] = packed
            if unk_map:
                has_unknown = True
                unknown_id = unk_map

        switch_bidx = idx.switch_bidx
        goal_sw = switch_bidx[goal_id]
        goal_sidxs: list[int] = []
        for bidx, ball in enumerate(_BALL_LEX):
            if (
                (self.goal_ball is None or self.goal_ball == ball)
                and (self.goal_balls is None or ball in self.goal_balls)
                and (goal_sw < 0 or goal_sw == bidx)
            ):
                goal_sidxs.append(goal_id * 3 + bidx)

        if _HAS_SCIPY and len(idx.id_to_node) >= 256:
            self._settle_scipy(
                idx, goal_sidxs, price_by_bidx, has_hard, hard_by_bidx,
                has_extra, extra_id, has_unknown, unknown_id,
            )
            return

        size = len(idx.id_to_node) * 3
        inf = math.inf
        dist = [inf] * size
        prev = [-1] * size
        via_arr = [-1] * size
        self._dist, self._prev, self._via_arr, self._dist_arr = dist, prev, via_arr, None
        self._via_cache = {}
        self._settled_price = price_by_bidx
        self._settled_unknown = unknown_id if has_unknown else None

        extra_get = extra_id.get if extra_id is not None else None
        unknown_get = unknown_id.get if unknown_id is not None else None
        back_adj = idx.back_adj
        lift_adj = idx.lift_adj
        has_lifts = idx.has_lifts
        spots = idx.spots
        heappop = heapq.heappop
        heappush = heapq.heappush
        switch_cost = SWITCH_COST
        trap_nids = idx.trap_nids
        trap_cost = TRAP_TRAFO_COST
        wide0, wide1 = WIDE

        origin_sidx = -1
        if self.origin is not None:
            onid = node_to_id.get(self.origin[0])
            obidx = _BALL_TO_LEX.get(self.origin[1])
            if onid is not None and obidx is not None:
                origin_sidx = onid * 3 + obidx

        queue: list[tuple[float, int]] = []
        for sidx in goal_sidxs:
            dist[sidx] = 0.0
            queue.append((0.0, sidx))

        most = inf
        while queue:
            cost, sidx = heappop(queue)
            if cost > dist[sidx]:
                continue
            if cost > most:
                break
            if sidx == origin_sidx:
                most = cost * wide0 + wide1
            nid = sidx // 3
            bidx = sidx - nid * 3
            sw = switch_bidx[nid]
            if sw >= 0:
                if sw != bidx:
                    continue
                came_as = _CAME_ALL
                node_sw_cost = trap_cost if nid in trap_nids else switch_cost
            else:
                came_as = (bidx,)
                node_sw_cost = 0.0
            steps = back_adj[nid]
            crossed = unknown_get(nid) if has_unknown else None
            into = spots[nid] if has_hard else None
            for before in came_as:
                switched = node_sw_cost if before != bidx else 0.0
                entered = hard_by_bidx[before].get(into, 0.0) if has_hard else 0.0
                lifted = lift_adj[nid] if (has_lifts and before == _PAPER_LEX) else None
                dear = price_by_bidx[before]
                if not has_extra and not entered:
                    if steps:
                        for prior_id, length, kind, psw in steps:
                            if psw >= 0 and psw != before:
                                continue
                            total = cost + length + switched + dear[kind]
                            psidx = prior_id * 3 + before
                            if total < dist[psidx]:
                                dist[psidx] = total
                                prev[psidx] = sidx
                                via_arr[psidx] = kind
                                heappush(queue, (total, psidx))
                    if lifted:
                        for prior_id, length, kind, psw in lifted:
                            if psw >= 0 and psw != before:
                                continue
                            total = cost + length + switched + dear[kind]
                            psidx = prior_id * 3 + before
                            if total < dist[psidx]:
                                dist[psidx] = total
                                prev[psidx] = sidx
                                via_arr[psidx] = kind
                                heappush(queue, (total, psidx))
                    if crossed:
                        for prior_id, length, kind, psw in crossed:
                            if psw >= 0 and psw != before:
                                continue
                            total = cost + length + switched + dear[kind]
                            psidx = prior_id * 3 + before
                            if total < dist[psidx]:
                                dist[psidx] = total
                                prev[psidx] = sidx
                                via_arr[psidx] = kind
                                heappush(queue, (total, psidx))
                else:
                    for source in (steps, lifted, crossed):
                        if not source:
                            continue
                        for prior_id, length, kind, psw in source:
                            if psw >= 0 and psw != before:
                                continue
                            total = cost + length + switched + dear[kind]
                            if has_extra:
                                total += extra_get((prior_id, nid, before), 0.0)
                            if entered and spots[prior_id] != into:
                                total += entered
                            psidx = prior_id * 3 + before
                            if total < dist[psidx]:
                                dist[psidx] = total
                                prev[psidx] = sidx
                                via_arr[psidx] = kind
                                heappush(queue, (total, psidx))
        self._settled_limit = most
        self._settled_book_ver = self.book.version

    def _build_geo_dist(self) -> tuple[list[float], float]:
        """Pure-geometry backward shortest path (3D Euclidean edge lengths, ball-agnostic)."""
        idx = self.ways._graph_index()
        v_count = len(idx.id_to_node)
        inf = math.inf
        geo = [inf] * v_count
        if self.goal_node is None:
            return geo, 0.0
        goal_id = idx.node_to_id.get(self.goal_node)
        if goal_id is None:
            return geo, 0.0
        places = idx.places
        back_adj = idx.back_adj
        lift_adj = idx.lift_adj
        has_lifts = idx.has_lifts
        unknown_id: dict[int, list[int]] = {}
        if self.unknown:
            dead = self.ways.dead
            node_to_id = idx.node_to_id
            for node, edges in self.unknown.items():
                nid = node_to_id.get(node)
                if nid is None:
                    continue
                priors = [
                    pid for prior, _, _ in edges
                    if prior not in dead and (pid := node_to_id.get(prior)) is not None
                ]
                if priors:
                    unknown_id[nid] = priors
        if _HAS_SCIPY and v_count >= 256:
            indptr, indices, w_arr = idx.ensure_geo_csr()
            if unknown_id:
                places_arr = idx.ensure_places_arr()
                u_extra: list[int] = []
                v_extra: list[int] = []
                for nid, priors in unknown_id.items():
                    for pid in priors:
                        u_extra.append(nid)
                        v_extra.append(pid)
                if u_extra:
                    # Splice unknown edges onto base geo CSR.
                    base_counts = np.diff(indptr)
                    u_ex = np.asarray(u_extra, dtype=np.int32)
                    v_ex = np.asarray(v_extra, dtype=np.int32)
                    ex_counts = np.bincount(u_ex, minlength=v_count).astype(np.int32)
                    new_counts = base_counts + ex_counts
                    new_indptr = np.empty(v_count + 1, dtype=np.int32)
                    new_indptr[0] = 0
                    np.cumsum(new_counts, out=new_indptr[1:])
                    total_e = int(new_indptr[-1])
                    new_indices = np.empty(total_e, dtype=np.int32)
                    new_w = np.empty(total_e, dtype=np.float64)
                    diff_ex = places_arr[u_ex] - places_arr[v_ex]
                    w_ex = np.sqrt((diff_ex * diff_ex).sum(axis=1))
                    ex_map: dict[int, tuple[list[int], list[float]]] = {}
                    for uu, vv, ww in zip(u_extra, v_extra, w_ex.tolist()):
                        entry = ex_map.get(uu)
                        if entry is None:
                            ex_map[uu] = ([vv], [ww])
                        else:
                            entry[0].append(vv)
                            entry[1].append(ww)
                    cur = 0
                    for r in sorted(ex_map):
                        if r > cur:
                            src0, src1 = int(indptr[cur]), int(indptr[r])
                            dst0 = int(new_indptr[cur])
                            span = src1 - src0
                            if span:
                                new_indices[dst0 : dst0 + span] = indices[src0:src1]
                                new_w[dst0 : dst0 + span] = w_arr[src0:src1]
                        b0, b1 = int(indptr[r]), int(indptr[r + 1])
                        d0 = int(new_indptr[r])
                        blen = b1 - b0
                        if blen:
                            new_indices[d0 : d0 + blen] = indices[b0:b1]
                            new_w[d0 : d0 + blen] = w_arr[b0:b1]
                        ev, ew = ex_map[r]
                        n_ex = len(ev)
                        new_indices[d0 + blen : d0 + blen + n_ex] = ev
                        new_w[d0 + blen : d0 + blen + n_ex] = ew
                        cur = r + 1
                    if cur < v_count:
                        src0, src1 = int(indptr[cur]), int(indptr[v_count])
                        dst0 = int(new_indptr[cur])
                        span = src1 - src0
                        if span:
                            new_indices[dst0 : dst0 + span] = indices[src0:src1]
                            new_w[dst0 : dst0 + span] = w_arr[src0:src1]
                    indptr, indices, w_arr = new_indptr, new_indices, new_w
            if len(indices):
                graph = _csr_matrix((w_arr, indices, indptr), shape=(v_count, v_count), copy=False)
                geo_arr = _csgraph_dijkstra(graph, directed=True, indices=goal_id)
                return memoryview(geo_arr), math.dist(places[goal_id], self.goal)
            geo[goal_id] = 0.0
            return geo, math.dist(places[goal_id], self.goal)
        has_unknown = bool(unknown_id)
        unknown_get = unknown_id.get
        dist_fn = math.dist
        heappop = heapq.heappop
        heappush = heapq.heappush
        geo[goal_id] = 0.0
        queue = [(0.0, goal_id)]
        while queue:
            d, nid = heappop(queue)
            if d > geo[nid]:
                continue
            pt = places[nid]
            steps = back_adj[nid]
            if steps:
                for pid, _, _, _ in steps:
                    nd = d + dist_fn(places[pid], pt)
                    if nd < geo[pid]:
                        geo[pid] = nd
                        heappush(queue, (nd, pid))
            if has_lifts:
                lifted = lift_adj[nid]
                if lifted:
                    for pid, _, _, _ in lifted:
                        nd = d + dist_fn(places[pid], pt)
                        if nd < geo[pid]:
                            geo[pid] = nd
                            heappush(queue, (nd, pid))
            if has_unknown:
                crossed = unknown_get(nid)
                if crossed:
                    for pid in crossed:
                        nd = d + dist_fn(places[pid], pt)
                        if nd < geo[pid]:
                            geo[pid] = nd
                            heappush(queue, (nd, pid))
        return geo, dist_fn(places[goal_id], self.goal)

    def min_distance(self, at: Point3) -> float:
        """Admissible lower bound on physical travel distance to the goal.

        Tightens straight-line Euclidean distance on winding/switchback tracks
        using ball-agnostic pure-geometry shortest paths over all physical edges
        (rolls, flights, lifts, breaks) discounted for 8-connected grid overhang
        and endpoint offsets. Always >= math.dist(at, self.goal).
        """
        euclid = math.dist(at, self.goal)
        if self.goal_node is None or self.ways.momentum or self.ways.blockers:
            return euclid
        unknown_count = sum(len(v) for v in self.unknown.values()) if self.unknown else 0
        if self._geo_dist is None or self._geo_unknown != unknown_count:
            self._geo_dist, self._geo_goal_gap = self._build_geo_dist()
            self._geo_unknown = unknown_count
        idx = self.ways._graph_index()
        node = self.node(at, 3)
        if node is None:
            return euclid
        nid = idx.node_to_id.get(node)
        if nid is None:
            return euclid
        geo = self._geo_dist[nid]
        if not math.isfinite(geo):
            return euclid
        start_gap = math.dist((at[0], at[1] - BALL_UP, at[2]), idx.places[nid])
        if start_gap > 3.5:
            return euclid
        bound = (geo - start_gap - self._geo_goal_gap - GOAL_TRIGGER_RADIUS) * GEO_DISCOUNT
        return bound if bound > euclid else euclid

    def start_from(self, at: Point3, ball: str) -> None:
        """Where the ball sets out: costs are worked out only as far from the
        goal as there, and somewhat beyond."""
        node = self.node(at, 5)
        self.origin = (node, ball) if node is not None else None
        self.tries = self.settled = 0
        if (
            not self.stale
            and self._settled_limit == math.inf
            and self._settled_book_ver == self.book.version
            and not self.extra
            and not self.places
        ):
            c0 = self.cost.get(self.origin, math.inf) if self.origin is not None else math.inf
            self._last_origin_cost = c0 if math.isfinite(c0) else math.inf
            if math.isfinite(c0):
                return
            self._join(already_settled=True)
            return
        self._last_origin_cost = math.inf
        self.stale = True
        self._join()

    def _join(self, *, already_settled: bool = False) -> None:
        """Where no way joins the start to the goal, takes the nearest ground
        across the break to be reachable somehow, break after break."""
        if self.origin is None or self.goal_node is None:
            return
        if not already_settled:
            self._settle()
        if self.origin in self.cost:
            return
        idx = self._index
        if idx is None:
            return
        node_to_id = idx.node_to_id
        origin_nid = node_to_id.get(self.origin[0])
        origin_bidx = _BALL_TO_LEX.get(self.origin[1])
        if origin_nid is None or origin_bidx is None:
            return
        origin_sidx = origin_nid * 3 + origin_bidx
        v_count = len(idx.id_to_node)
        size = v_count * 3
        switch_bidx = idx.switch_bidx
        back_adj = idx.back_adj
        lift_adj = idx.lift_adj
        has_lifts = idx.has_lifts
        fwd_adj = idx.ensure_fwd_adj()
        places_arr = idx.ensure_places_arr()
        places = idx.places
        id_to_node = idx.id_to_node

        is_rim_np = idx.ensure_is_rim(self.ways.rim)
        is_rim = bytearray(is_rim_np.tobytes())

        allowed_kind = [
            [_flight_allowed(ball, kind) for kind in self.ways.kinds]
            for ball in _BALL_LEX
        ]

        # Track pre-existing and newly added unknown edges by integer ID.
        extra_fwd: dict[int, list[tuple[int, int]]] = defaultdict(list)
        extra_back: dict[int, list[tuple[int, int]]] = defaultdict(list)
        if self.unknown:
            dead = self.ways.dead
            for vnode, edges in self.unknown.items():
                vnid = node_to_id.get(vnode)
                if vnid is None:
                    continue
                for unode, _, kind in edges:
                    if unode in dead:
                        continue
                    unid = node_to_id.get(unode)
                    if unid is not None:
                        extra_fwd[unid].append((vnid, kind))
                        extra_back[vnid].append((unid, kind))

        # Initial backward-reachable set comes directly from the failed _settle() (most=inf).
        dist_np = np.isfinite(
            self._dist_arr if self._dist_arr is not None else np.asarray(self._dist, dtype=np.float64)
        )
        goal_reach = bytearray(dist_np.tobytes())
        dist_2d = dist_np.reshape(v_count, 3)
        goal_rim: tuple[list[int], list[int], list[int]] = (
            np.nonzero(dist_2d[:, 0] & is_rim_np)[0].tolist(),
            np.nonzero(dist_2d[:, 1] & is_rim_np)[0].tolist(),
            np.nonzero(dist_2d[:, 2] & is_rim_np)[0].tolist(),
        )
        inf = math.inf

        near_reach = bytearray(size)
        near_rim: tuple[list[int], list[int], list[int]] = ([], [], [])
        near_reach[origin_sidx] = 1
        if is_rim[origin_nid]:
            near_rim[origin_bidx].append(origin_nid)
        fq: deque[int] = deque([origin_sidx])

        def drain_forward() -> None:
            while fq:
                sidx = fq.popleft()
                nid = sidx // 3
                bidx = sidx - nid * 3
                ak = allowed_kind[bidx]
                for target_nid, is_lift, kind in fwd_adj[nid]:
                    if is_lift and bidx != _PAPER_LEX:
                        continue
                    if not ak[kind]:
                        continue
                    sw = switch_bidx[target_nid]
                    nb = sw if sw >= 0 else bidx
                    tsidx = target_nid * 3 + nb
                    if not near_reach[tsidx]:
                        near_reach[tsidx] = 1
                        if is_rim[target_nid]:
                            near_rim[nb].append(target_nid)
                        fq.append(tsidx)
                ef = extra_fwd.get(nid)
                if ef:
                    for target_nid, kind in ef:
                        if not ak[kind]:
                            continue
                        sw = switch_bidx[target_nid]
                        nb = sw if sw >= 0 else bidx
                        tsidx = target_nid * 3 + nb
                        if not near_reach[tsidx]:
                            near_reach[tsidx] = 1
                            if is_rim[target_nid]:
                                near_rim[nb].append(target_nid)
                            fq.append(tsidx)

        bq: deque[int] = deque()

        def drain_backward() -> None:
            while bq:
                sidx = bq.popleft()
                nid = sidx // 3
                bidx = sidx - nid * 3
                sw = switch_bidx[nid]
                if sw >= 0:
                    if sw != bidx:
                        continue
                    came_as = _CAME_ALL
                else:
                    came_as = (bidx,)
                steps = back_adj[nid]
                eb = extra_back.get(nid)
                for before in came_as:
                    ak = allowed_kind[before]
                    if steps:
                        for pid, _, kind, psw in steps:
                            if (psw >= 0 and psw != before) or not ak[kind]:
                                continue
                            psidx = pid * 3 + before
                            if not goal_reach[psidx]:
                                goal_reach[psidx] = 1
                                if is_rim[pid]:
                                    goal_rim[before].append(pid)
                                bq.append(psidx)
                    if has_lifts and before == _PAPER_LEX:
                        lifted = lift_adj[nid]
                        if lifted:
                            for pid, _, kind, psw in lifted:
                                if (psw >= 0 and psw != before) or not ak[kind]:
                                    continue
                                psidx = pid * 3 + before
                                if not goal_reach[psidx]:
                                    goal_reach[psidx] = 1
                                    if is_rim[pid]:
                                        goal_rim[before].append(pid)
                                    bq.append(psidx)
                    if eb:
                        for pid, kind in eb:
                            psw = switch_bidx[pid]
                            if (psw >= 0 and psw != before) or not ak[kind]:
                                continue
                            psidx = pid * 3 + before
                            if not goal_reach[psidx]:
                                goal_reach[psidx] = 1
                                if is_rim[pid]:
                                    goal_rim[before].append(pid)
                                bq.append(psidx)

        drain_forward()
        added_any = False
        for _ in range(BREAKS):
            if goal_reach[origin_sidx]:
                break
            best_score = inf
            best_dist = inf
            best_u = -1
            best_v = -1
            trafos = self.ways.trafos
            for bidx in _CAME_ALL:  # Wood, Stone, Paper (matches BALLS order)
                a_nids = near_rim[bidx]
                if not a_nids:
                    # Fallback when origin is stranded on fresh/isolated nodes with no static rim.
                    a_nids = np.nonzero(
                        np.frombuffer(near_reach, dtype=np.uint8).reshape(v_count, 3)[:, bidx]
                    )[0].tolist()
                b_nids = goal_rim[bidx]
                if not a_nids or not b_nids:
                    continue
                ball_name = _BALL_LEX[bidx]
                pa = places_arr[a_nids]
                pb = places_arr[b_nids]
                if _HAS_SCIPY and len(a_nids) * len(b_nids) > 4096:
                    tree = _cKDTree(pb)
                    dists, nn = tree.query(pa)
                    k = int(np.argmin(dists))
                    d = float(dists[k])
                    cand_u = a_nids[k]
                    cand_v = b_nids[int(nn[k])]
                else:
                    d = inf
                    cand_u = -1
                    cand_v = -1
                    for first in range(0, len(pa), 512):
                        apart = np.linalg.norm(
                            pa[first : first + 512, None, :] - pb[None, :, :], axis=2
                        )
                        k0, k1 = np.unravel_index(int(apart.argmin()), apart.shape)
                        dd = float(apart[k0, k1])
                        if dd < d:
                            d = dd
                            cand_u = a_nids[first + int(k0)]
                            cand_v = b_nids[int(k1)]
                if cand_u < 0 or d >= best_score:
                    continue
                score = d
                if trafos:
                    p_u, p_v = places[cand_u], places[cand_v]
                    sw_v_idx = switch_bidx[cand_v]
                    sw_v_name = _BALL_LEX[sw_v_idx] if sw_v_idx >= 0 else None
                    hit_ball = _flight_trafo_ball(
                        trafos, p_u[0], p_u[1], p_u[2], p_v[0], p_v[1], p_v[2], 0.0, sw_v_name,
                    )
                    if hit_ball is not None and hit_ball != ball_name:
                        score = d + TRAFO_BREAK_PENALTY
                        # Look for a slightly farther pair that does not cross a foreign trafo.
                        cap = min(best_score, score)
                        if _HAS_SCIPY and len(a_nids) * len(b_nids) > 4096:
                            order = np.argsort(dists)
                            for oi in order[:64].tolist():
                                od = float(dists[oi])
                                if od >= cap:
                                    break
                                ou = a_nids[oi]
                                ov = b_nids[int(nn[oi])]
                                opu, opv = places[ou], places[ov]
                                osw = switch_bidx[ov]
                                ohit = _flight_trafo_ball(
                                    trafos, opu[0], opu[1], opu[2], opv[0], opv[1], opv[2],
                                    0.0, _BALL_LEX[osw] if osw >= 0 else None,
                                )
                                if ohit is None or ohit == ball_name:
                                    cand_u, cand_v, d, score = ou, ov, od, od
                                    break
                        else:
                            for first in range(0, len(pa), 512):
                                apart = np.linalg.norm(
                                    pa[first : first + 512, None, :] - pb[None, :, :], axis=2
                                )
                                mask = apart < cap
                                if not mask.any():
                                    continue
                                ri_m, ci_m = np.nonzero(mask)
                                vals = apart[ri_m, ci_m]
                                for idx_m in np.argsort(vals).tolist():
                                    od = float(vals[idx_m])
                                    if od >= cap:
                                        break
                                    ou = a_nids[first + int(ri_m[idx_m])]
                                    ov = b_nids[int(ci_m[idx_m])]
                                    opu, opv = places[ou], places[ov]
                                    osw = switch_bidx[ov]
                                    ohit = _flight_trafo_ball(
                                        trafos, opu[0], opu[1], opu[2], opv[0], opv[1], opv[2],
                                        0.0, _BALL_LEX[osw] if osw >= 0 else None,
                                    )
                                    if ohit is None or ohit == ball_name:
                                        cand_u, cand_v, d, score, cap = ou, ov, od, od, od
                                        break
                if score < best_score:
                    best_score = score
                    best_dist = d
                    best_u = cand_u
                    best_v = cand_v
            if best_u < 0:
                break
            u_node, v_node = id_to_node[best_u], id_to_node[best_v]
            pu, pv = places[best_u], places[best_v]
            rise = max(0.0, pv[1] - pu[1])
            cost = UNKNOWN_COST[0] + UNKNOWN_COST[1] * best_dist + UNKNOWN_COST[2] * rise
            kind = self.ways.unknown(pu, pv)
            if rise > MOST_RISE and self.ways.kinds[kind] == ('unknown', 'P_Modul_30_Wippe'):
                cost += 600.0
            while len(allowed_kind[0]) <= kind:
                for bidx in range(3):
                    allowed_kind[bidx].append(True)
            self.unknown[v_node].append((u_node, cost, kind))
            extra_fwd[best_u].append((best_v, kind))
            extra_back[best_v].append((best_u, kind))
            added_any = True

            # Incrementally propagate forward reachability across u -> v.
            sw_v = switch_bidx[best_v]
            for bidx in range(3):
                if near_reach[best_u * 3 + bidx]:
                    nb = sw_v if sw_v >= 0 else bidx
                    tsidx = best_v * 3 + nb
                    if not near_reach[tsidx]:
                        near_reach[tsidx] = 1
                        if is_rim[best_v]:
                            near_rim[nb].append(best_v)
                        fq.append(tsidx)
            if fq:
                drain_forward()

            # Incrementally propagate backward reachability across v -> u.
            psw_u = switch_bidx[best_u]
            for bidx in range(3):
                if not goal_reach[best_v * 3 + bidx]:
                    continue
                if sw_v >= 0:
                    if sw_v != bidx:
                        continue
                    came_as = _CAME_ALL
                else:
                    came_as = (bidx,)
                for before in came_as:
                    if psw_u >= 0 and psw_u != before:
                        continue
                    usidx = best_u * 3 + before
                    if not goal_reach[usidx]:
                        goal_reach[usidx] = 1
                        if is_rim[best_u]:
                            goal_rim[before].append(best_u)
                        bq.append(usidx)
            if bq:
                drain_backward()

        if added_any:
            self._unknown_csr_cache = None
            self._settle()

    def spot(self, node: Node) -> tuple:
        """The place a node is in."""
        found = self._spots.get(node)
        if found is None:
            at = self.place(node)
            found = self._spots[node] = (
                math.floor(at[0] / PLACE[0]), math.floor(at[1] / PLACE[1]),
                math.floor(at[2] / PLACE[0]),
            )
        return found

    def node(self, at: Point3, reach: int = 3) -> Node | None:
        """The node the ball at a place is on, or nearest."""
        return nearest(self.ground, (at[0], at[1] - BALL_UP, at[2]), reach)

    def place(self, node: Node) -> Point3:
        return self.ways.place(node)

    def _from(self, at: Point3, ball: str) -> tuple[Node | None, float]:
        """The node a ball at a place counts from, and what it costs to get
        there: the one it is on, or, off the ground (in the air, on a
        mechanism), the one within OFF_GROUND it is cheapest to the goal by."""
        idx = self._index
        dist = self._dist
        if idx is None or len(dist) == 0:
            return None, 0.0
        fcache = self._from_cache
        fkey = (at, ball)
        hit = fcache.get(fkey)
        if hit is not None:
            return hit
        bidx = _BALL_TO_LEX.get(ball)
        if bidx is None:
            return None, 0.0
        node_to_id = idx.node_to_id
        inf = math.inf
        node = self.node(at)
        if node is not None:
            nid = node_to_id.get(node)
            if nid is not None and dist[nid * 3 + bidx] < inf:
                res = (node, 0.0)
                if len(fcache) >= 1024:
                    fcache.clear()
                fcache[fkey] = res
                return res
        i, j = math.floor(at[0] / CELL), math.floor(at[2] / CELL)
        best_node, best_total, best_known = None, inf, 0.0
        reach = OFF_GROUND[0]
        off_scale = OFF_GROUND[1]
        layers_get = self.ground.layers.get
        for di in range(-reach, reach + 1):
            ci = i + di
            cx = centre(ci)
            for dj in range(-reach, reach + 1):
                cj = j + dj
                heights = layers_get((ci, cj))
                if not heights:
                    continue
                cz = centre(cj)
                for k, h in enumerate(heights):
                    cand = (ci, cj, k)
                    nid = node_to_id.get(cand)
                    if nid is None:
                        continue
                    known = dist[nid * 3 + bidx]
                    if known < inf:
                        dx = cx - at[0]
                        dy = (h + BALL_UP) - at[1]
                        dz = cz - at[2]
                        off = off_scale * math.sqrt(dx * dx + dy * dy + dz * dz)
                        if dy > 0.5:
                            off += 15.0 * (dy - 0.5)
                        horiz = math.hypot(dx, dz)
                        if horiz > 3.5:
                            off += 100.0 + 18.0 * (horiz - 3.5)
                        total = known + off
                        if total < best_total:
                            best_node = cand
                            best_total = total
                            best_known = known
        res = (best_node, best_total - best_known) if best_node is not None else (None, 0.0)
        if len(fcache) >= 1024:
            fcache.clear()
        fcache[fkey] = res
        return res

    def remaining(self, at: Point3, ball: str) -> float:
        """The cost to the goal from a place with a ball; past NOWHERE where
        no way is known."""
        if self.stale:
            self._settle()
        node, off = self._from(at, ball)
        if node is not None:
            idx = self._index
            assert idx is not None
            return self._dist[idx.node_to_id[node] * 3 + _BALL_TO_LEX[ball]] + off
        return NOWHERE + math.dist(at, self.goal)

    def _trace(
        self, at: Point3, ball: str, cells: float,
    ) -> tuple[
        list[tuple[Node, Node, str, int]],
        list[Point3],
        list[float],
        list[tuple[int, int, int]],
        int,
    ]:
        """Trace and cache the settled path prefix from (at, ball) up to at least cells."""
        if self.stale:
            self._settle()
        at_key = (at, ball)
        by_at = self._trace_by_at
        if at_key in by_at:
            entry = by_at[at_key]
            if entry is None:
                return [], [], [], [], 0
            idx = self._index
            assert idx is not None
        else:
            node, _ = self._from(at, ball)
            if node is None:
                if len(by_at) >= 1024:
                    by_at.clear()
                by_at[at_key] = None
                return [], [], [], [], 0
            idx = self._index
            assert idx is not None
            nid = idx.node_to_id[node]
            key = nid * 3 + _BALL_TO_LEX[ball]
            cache = self._path_cache
            entry = cache.get(key)
            if entry is None:
                entry = [
                    [],
                    [idx.places[nid]],
                    [0.0],
                    [idx.spots[nid]],
                    False,
                    key,
                    node,
                    ball,
                ]
                if len(cache) >= 1024:
                    del cache[next(iter(cache))]
                cache[key] = entry
            if len(by_at) >= 1024:
                by_at.clear()
            by_at[at_key] = entry
        steps_l, places_l, cum_l, spots_l, done, sidx, cur_node, cur_ball = entry
        if not done and cum_l[-1] < cells:
            id_to_node = idx.id_to_node
            places = idx.places
            spots = idx.spots
            prev = self._prev
            via_arr = self._via_arr
            edge_kind = self._edge_kind
            dist_fn = math.dist
            target = cells if (math.isinf(cells) or cells < 24.0) else max(cells, 80.0)
            gone = cum_l[-1]
            cur_pt = places_l[-1]
            while gone < target:
                nxt = prev[sidx]
                if nxt < 0:
                    done = True
                    break
                nxt_nid = nxt // 3
                nxt_node = id_to_node[nxt_nid]
                nxt_pt = places[nxt_nid]
                kind = via_arr[sidx] if via_arr is not None else edge_kind(sidx)
                steps_l.append((cur_node, nxt_node, cur_ball, kind))
                gone += dist_fn(cur_pt, nxt_pt)
                places_l.append(nxt_pt)
                cum_l.append(gone)
                spots_l.append(spots[nxt_nid])
                sidx = nxt
                cur_node = nxt_node
                cur_pt = nxt_pt
                cur_ball = _BALL_LEX[nxt - nxt_nid * 3]
            entry[4] = done
            entry[5] = sidx
            entry[6] = cur_node
            entry[7] = cur_ball
        if not steps_l or cells <= 0.0:
            return steps_l, places_l, cum_l, spots_l, 0
        if cum_l[-1] < cells:
            count = len(steps_l)
        else:
            count = min(len(steps_l), bisect_left(cum_l, cells))
        return steps_l, places_l, cum_l, spots_l, count

    def ahead(self, at: Point3, ball: str, cells: float) -> list[Point3]:
        """The way toward the goal from a place, as far as cells along it:
        the places of its nodes, the first the one the ball is on.  Empty
        where no way is known."""
        if self.stale:
            self._settle()
        at_key = (at, ball)
        by_at = self._trace_by_at
        if at_key in by_at:
            entry = by_at[at_key]
            if entry is None:
                return []
            steps_l, places_l, cum_l, _, done, _, _, _ = entry
            if done or cum_l[-1] >= cells:
                if not steps_l or cells <= 0.0:
                    return places_l[:1] if places_l else []
                k = len(steps_l) if cum_l[-1] < cells else min(len(steps_l), bisect_left(cum_l, cells))
                return places_l[: k + 1]
        node, _ = self._from(at, ball)
        if node is None:
            return []
        idx = self._index
        assert idx is not None
        nid = idx.node_to_id[node]
        sidx = nid * 3 + _BALL_TO_LEX[ball]
        entry = self._path_cache.get(sidx)
        if entry is not None:
            if len(by_at) >= 1024:
                by_at.clear()
            by_at[at_key] = entry
            steps_l, places_l, cum_l, _, done, _, _, _ = entry
            if done or cum_l[-1] >= cells:
                if not steps_l or cells <= 0.0:
                    return places_l[:1] if places_l else []
                k = len(steps_l) if cum_l[-1] < cells else min(len(steps_l), bisect_left(cum_l, cells))
                return places_l[: k + 1]
        places = idx.places
        prev = self._prev
        way, gone = [places[nid]], 0.0
        dist_fn = math.dist
        while gone < cells:
            nxt = prev[sidx]
            if nxt < 0:
                break
            sidx = nxt
            pt = places[sidx // 3]
            gone += dist_fn(way[-1], pt)
            way.append(pt)
        return way

    def steps(self, at: Point3, ball: str, cells: float) -> list[tuple[Node, Node, str, int]]:
        """The steps of the way from a place, as far as cells along it: from
        node, to node, the ball it is taken with, its kind."""
        steps_l, _, _, _, count = self._trace(at, ball, cells)
        return steps_l[:count]

    def break_count(
        self, at: Point3, ball: str, *, exact: bool = False,
    ) -> tuple[int, float]:
        """Return `(unknown_breaks, remaining_cost)` along the best settled route from `(at, ball)`.

        With `exact=True`, require the ball's grounded node itself (`self.node(at)`) to be
        reachable rather than snapping up to `OFF_GROUND` cells across gaps or layers.
        """
        if self.stale:
            self._settle()
        if exact:
            sn = self.node(at)
            if sn is None:
                return (1 << 20, math.inf)
            rem = self.cost.get((sn, ball), math.inf)
            if not math.isfinite(rem) or rem >= NOWHERE:
                return (1 << 20, math.inf)
            steps_l, _, _, _, count = self._trace(
                (centre(sn[0]), self.ground.layers[sn[:2]][sn[2]] + BALL_UP, centre(sn[1])),
                ball,
                math.inf,
            )
            kinds = self.ways.kinds
            breaks = sum(1 for i in range(count) if kinds[steps_l[i][3]][0] == 'unknown')
            return (breaks, rem)
        rem = self.remaining(at, ball)
        if rem >= NOWHERE:
            return (1 << 20, math.inf)
        steps_l, _, _, _, count = self._trace(at, ball, math.inf)
        kinds = self.ways.kinds
        breaks = sum(1 for i in range(count) if kinds[steps_l[i][3]][0] == 'unknown')
        return (breaks, rem)

    def condition(self, step: tuple[Node, Node, str, int]) -> Flight | Lift | None:
        """The physical condition for a chosen edge, apart from its cost kind."""
        start, end, ball, kind = step
        k_tuple = self.ways.kinds[kind]
        name = k_tuple[0]
        if name in ('lift', 'blocked lift'):
            return self.ways.lift_conditions[(start, end)]
        if name == 'flight':
            if len(k_tuple) >= 4 and k_tuple[3] is not None:
                stored_b = self.ways.flight_conditions_ball.get((start, end, k_tuple[3]))
                if stored_b is not None:
                    return stored_b
            stored_ball = self.ways.flight_conditions_ball.get((start, end, ball))
            if stored_ball is not None and (start, end) not in self.ways.flight_conditions:
                return stored_ball
            stored = self.ways.flight_conditions.get((start, end))
            if stored is not None:
                return stored
            x, h, z = self.place(start)
            tx, th, tz = self.place(end)
            time = math.sqrt(2.0 * (max(h - th, 0.0) + SAG) / GRAVITY)
            return Flight(math.hypot(tx - x, tz - z) / time)
        return None

    def first_hard(self, at: Point3, ball: str, cells: float) -> tuple[float, tuple]:
        """Distance along the way to the first non-open step within cells, and its kind."""
        steps_l, _, cum_l, _, count = self._trace(at, ball, cells)
        if not count:
            return math.inf, ('roll', 'open')
        kinds = self.ways.kinds
        open_id = self.ways._kinds.get(('roll', 'open'), -1)
        for idx_s in range(count):
            kind = steps_l[idx_s][3]
            if kind != open_id:
                return cum_l[idx_s], kinds[kind]
        return math.inf, ('roll', 'open')

    def ahead_kind(self, at: Point3, ball: str, cells: float) -> tuple:
        """The kind of the first step of the way ahead that is no roll on
        open ground: what an option taken here has to get past."""
        _, kind = self.first_hard(at, ball, cells)
        return kind

    def learn(
        self, at: Point3, ball: str, cells: float, ended: Point3, failed: float = 0.0
    ) -> None:
        """Takes in what a try along the way from at came to: it ended at
        ended, having failed there (lost the ball, or got no further) by
        failed, or not (0).  The steps it got past are counted won, each for
        its kind; the one it failed at, lost, and it and the steps about it
        cost more here from now on.  The costs are worked out again once
        enough is blamed."""
        steps_all, places_all, _, spots_all, count = self._trace(at, ball, cells)
        if not count:
            return
        ex, ey, ez = ended
        ball_up = BALL_UP
        min_dy = math.inf
        for n in range(count):
            dy = abs(places_all[n][1] + ball_up - ey)
            if dy < min_dy:
                min_dy = dy
        use_y = min_dy <= 6.0
        best_score = math.inf
        near = 0
        hypot = math.hypot
        if use_y:
            for n in range(count):
                px, py, pz = places_all[n]
                score = hypot(px - ex, pz - ez) + abs(py + ball_up - ey) * 0.75
                if score < best_score:
                    best_score = score
                    near = n
        else:
            for n in range(count):
                px, _, pz = places_all[n]
                score = hypot(px - ex, pz - ez)
                if score < best_score:
                    best_score = score
                    near = n
        if failed:
            # Never credit a gap jump as won if the ball fell below its landing nearby.
            dist_fn = math.dist
            for m in range(max(0, near - 2), near):
                u, v = places_all[m], places_all[m + 1]
                if dist_fn(u, v) > 2.5 and ey < v[1] - 1.5:
                    near = m
                    break
        passed_end = near if not failed else max(0, near - 1)
        book_step = self.book.step
        kinds = self.ways.kinds
        places_dict = self.places
        seen_spots: set[tuple] = set()
        for idx_s in range(passed_end):
            _, _, with_, kind = steps_all[idx_s]
            book_step(with_, kinds[kind], True)
            sk = (spots_all[idx_s + 1], with_)
            if sk not in seen_spots:
                seen_spots.add(sk)
                entry = places_dict.get(sk)
                if entry is None:
                    places_dict[sk] = [1, 0]
                else:
                    entry[0] += 1
        if not failed:
            return
        about_start = max(0, near - 1)
        about_end = min(count, near + BLAME_STEPS - 1)
        fault_idx = min(about_start + 1, about_end - 1)
        for idx_s in range(about_start, about_end):
            if kinds[steps_all[idx_s][3]][0] != 'roll':
                fault_idx = idx_s
                break
        at_fault = steps_all[fault_idx]
        book_step(at_fault[2], kinds[at_fault[3]], False)
        fk = (spots_all[fault_idx + 1], at_fault[2])
        f_entry = places_dict.get(fk)
        if f_entry is None:
            places_dict[fk] = [0, 1]
        else:
            f_entry[1] += 1
        extra = self.extra
        for idx_s in range(about_start, about_end):
            node, step, with_, _ = steps_all[idx_s]
            extra[(node, step, with_)] += failed
        self.blamed += failed
        # (the longer the search has gone on, the further apart: a long one learns slowly)
        if self.blamed >= SETTLE_AT and self.tries - self.settled >= max(
            SETTLE_TRIES, self.tries // SETTLE_PART
        ):
            self.stale, self.blamed = True, 0.0
            self.version += 1
