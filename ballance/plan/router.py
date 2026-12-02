"""Deterministic 3D obstacle-avoiding state-lattice A* router and
`level_graph.json` -> standard `route.json` single-compiler front-end.

Key guarantees:
  1. Single compiler architecture: emits standard `schema_version: 1` `route.json`
     consumed directly by `ballance.route.build`, `Layout`, `clashes`,
     `layered_falls`, `routes_witness`, and `pack_release`.
  2. Exact local-origin & port-pose preservation: 2.5u/5.0u lattices are used
     strictly as coarse search indices; start/goal poses keep exact floating-point
     positions (e.g. non-2.5u start exit X=12.39), headings, slopes, and sections
     verified via `ports.connect()` with zero cracks.
  3. Two-tier referee: `core.space.Space` conservative screening during A* search,
     followed by exact post-emission `Layout` + `clashes` + CP-sweep verification.
  4. Bounded budget + 1-step deterministic local undo/re-route for bottlenecks +
     explicit 3-class failure diagnostics (`invalid_constraint`,
     `priority_conflict`, `budget_exhausted`).
  5. Input-order permutation invariance & strict override conflict detection.
"""

from __future__ import annotations

import copy
import heapq
import math
import tempfile
from dataclasses import dataclass, field
from pathlib import Path
from typing import Any

from ..core.geometry import HEADINGS, at, left_of, right_of
from ..core.path import sample_path
from ..core.space import Space, Volume, bounds, inflate
from ..game.measures import (
    BALL_RADIUS,
    CHECKPOINT_GAP,
    CHECKPOINT_OPENING,
    CLASH_HEADROOM,
    FUNNEL,
    ROAD_ABOVE_MARKER,
    START_OPENING,
)
from ..kit.floors import CELL, NARROW, RISE, WALL
from ..route import editing, endpoint
from ..route.assets import Assets
from ..route.clashes import clashes
from ..route.layout import Layout
from ..route.witness import compile_routes_witness
from .calibration import planner_identity, surface_limits, validate_grade
from .graph import CanonicalGraph, EdgeSpec, NodeSpec, PlanFailure, load_level_graph


@dataclass(frozen=True)
class PortPose:
    x: float
    y: float
    z: float
    heading: tuple[float, float]
    slope: float = 0.0
    section: str = 'floor'
    width: float = NARROW

    def pos3(self) -> tuple[float, float, float]:
        return (self.x, self.y, self.z)


@dataclass(frozen=True)
class CorridorRequest:
    edge_id: str
    priority: int
    start: PortPose
    goal: PortPose
    ball_kind: str = 'Wood'
    surface: str = 'floor_path'
    grid_step: float = 5.0
    vert_step: float = 2.5
    clearance_margin: float = 0.5
    ignore_owners: tuple[str, ...] = ()


@dataclass
class RoutedCorridor:
    edge_id: str
    segments: list[dict[str, Any]]
    world_points: list[tuple[float, float, float]]
    volumes: list[Volume]
    expansions_used: int
    width: float
    end_pose: PortPose


@dataclass
class PlanResult:
    route: dict[str, Any]
    graph_sha256: str
    planner_meta: dict[str, Any]
    corridors: dict[str, RoutedCorridor] = field(default_factory=dict)
    reroute_log: list[dict[str, Any]] = field(default_factory=list)


# Local 4 cardinal headings in `(forward, right)` frame:
#   0: (+1, 0)  forward
#   1: (0, +1)  right
#   2: (-1, 0)  backward
#   3: (0, -1)  left
_LOCAL_DIRS: tuple[tuple[float, float], ...] = (
    (1.0, 0.0),
    (0.0, 1.0),
    (-1.0, 0.0),
    (0.0, -1.0),
)


def _local_to_world(
    origin: tuple[float, float, float],
    heading: tuple[float, float],
    pt: tuple[float, float, float],
) -> tuple[float, float, float]:
    wx, wz = at((origin[0], origin[2]), heading, pt[0], pt[1])
    return (wx, origin[1] + pt[2], wz)


def _world_to_local(
    origin: tuple[float, float, float],
    heading: tuple[float, float],
    pt: tuple[float, float, float],
) -> tuple[float, float, float]:
    r = right_of(heading)
    dx, dy, dz = pt[0] - origin[0], pt[1] - origin[1], pt[2] - origin[2]
    fwd = dx * heading[0] + dz * heading[1]
    rgt = dx * r[0] + dz * r[1]
    return (fwd, rgt, dy)


def _world_dir_to_local(
    ref_heading: tuple[float, float],
    world_dir: tuple[float, float],
) -> tuple[float, float]:
    r = right_of(ref_heading)
    lf = world_dir[0] * ref_heading[0] + world_dir[1] * ref_heading[1]
    lr = world_dir[0] * r[0] + world_dir[1] * r[1]
    mag = math.hypot(lf, lr)
    return (lf / mag, lr / mag) if mag > 1e-12 else (1.0, 0.0)


def _segment_box(
    a: tuple[float, float, float],
    b: tuple[float, float, float],
    *,
    width: float,
    margin: float,
) -> tuple[float, float, float, float, float, float]:
    hw = width / 2.0 + margin
    return (
        min(a[0], b[0]) - hw,
        max(a[0], b[0]) + hw,
        min(a[1], b[1]) - WALL,
        max(a[1], b[1]) + RISE + CLASH_HEADROOM,
        min(a[2], b[2]) - hw,
        max(a[2], b[2]) + hw,
    )


def _certify_cubic_segment(
    start_pt: tuple[float, float, float],
    start_dir: tuple[float, float],
    start_slope: float,
    end_pt: tuple[float, float, float],
    end_dir: tuple[float, float],
    end_slope: float,
    *,
    min_radius: float,
    max_grade: float,
) -> list[list[float]] | None:
    """Solve a certified C1 cubic Bézier in local `(forward, right, up)` coordinates
    connecting `(start_pt, start_dir, start_slope)` to `(end_pt, end_dir, end_slope)`
    using `endpoint._certify`'s exact Bernstein curvature & grade certification."""
    # Express delta in start_dir frame so endpoint._certify applies directly!
    s_right = (-start_dir[1], start_dir[0])
    df = end_pt[0] - start_pt[0]
    dr = end_pt[1] - start_pt[1]
    du = end_pt[2] - start_pt[2]
    rel_f = df * start_dir[0] + dr * start_dir[1]
    rel_r = df * s_right[0] + dr * s_right[1]
    rel_end = (rel_f, rel_r, du)
    span = math.hypot(rel_f, rel_r)
    if span < 1.0:
        return None
    eh_f = end_dir[0] * start_dir[0] + end_dir[1] * start_dir[1]
    eh_r = end_dir[0] * s_right[0] + end_dir[1] * s_right[1]
    if max(abs(start_slope), abs(end_slope)) > max_grade + 1e-6:
        return None

    # Include exact 90-degree circular-arc Bezier factor kappa/sqrt(2) ~= 0.3905
    # so 90-degree curved launches certify cleanly right down to min_radius!
    scales = (1 / 3, 0.3905, 0.25, 0.45, 0.6, 0.2, 0.75, 1.0)
    candidates = [(span * s, span * s) for s in scales] + [
        (span * a, span * b) for a, b in ((0.25, 0.5), (0.5, 0.25), (0.35, 0.7), (0.7, 0.35))
    ]
    for first, last in candidates:
        controls = (
            (0.0, 0.0, 0.0),
            (first, 0.0, first * start_slope),
            (rel_end[0] - last * eh_f, rel_end[1] - last * eh_r, rel_end[2] - last * end_slope),
            rel_end,
        )
        if endpoint._certify(controls, min_radius, max_grade):
            # Transform control points 1, 2, 3 back to global-local `(forward, right, up)`.
            out: list[list[float]] = []
            for p in controls[1:]:
                lf = start_pt[0] + p[0] * start_dir[0] + p[1] * s_right[0]
                lr = start_pt[1] + p[0] * start_dir[1] + p[1] * s_right[1]
                lu = start_pt[2] + p[2]
                out.append([round(lf, 6), round(lr, 6), round(lu, 6)])
            out[-1] = [round(end_pt[0], 6), round(end_pt[1], 6), round(end_pt[2], 6)]
            return out
    return None


def _sample_cubic_world(
    origin: tuple[float, float, float],
    ref_heading: tuple[float, float],
    start_local: tuple[float, float, float],
    bez_pts: list[list[float]],
    *,
    steps: int = 10,
) -> list[tuple[float, float, float]]:
    p0 = start_local
    p1, p2, p3 = tuple(bez_pts[0]), tuple(bez_pts[1]), tuple(bez_pts[2])
    out: list[tuple[float, float, float]] = []
    for k in range(steps + 1):
        t = k / steps
        mt = 1.0 - t
        pt = tuple(
            (mt**3) * p0[i]
            + 3.0 * (mt**2) * t * p1[i]
            + 3.0 * mt * (t**2) * p2[i]
            + (t**3) * p3[i]
            for i in range(3)
        )
        out.append(_local_to_world(origin, ref_heading, pt))
    return out


def _query_polyline_collisions(
    space: Space,
    world_pts: list[tuple[float, float, float]],
    *,
    width: float,
    margin: float,
    ignore_owners: tuple[str, ...],
    blocking_counts: dict[str, int],
) -> bool:
    """Return True if ANY segment collides in `space`, updating `blocking_counts`."""
    hit_any = False
    for a, b in zip(world_pts, world_pts[1:]):
        sb = _segment_box(a, b, width=width, margin=margin)
        hits = space.query([sb], ignore=ignore_owners)
        if hits:
            hit_any = True
            for h in hits:
                ow = str(h['owner'])
                blocking_counts[ow] = blocking_counts.get(ow, 0) + 1
    return hit_any


def _coalesce_path_segments(raw_segments: list[dict[str, Any]]) -> list[dict[str, Any]]:
    """Merge consecutive colinear same-slope line segments while preserving arcs and Beziers."""
    if len(raw_segments) <= 1:
        return list(raw_segments)
    out: list[dict[str, Any]] = []
    cur_pos = (0.0, 0.0, 0.0)
    prev_start = (0.0, 0.0, 0.0)
    prev_vec: tuple[float, float, float] | None = None

    for seg in raw_segments:
        if 'line' in seg:
            end = tuple(float(v) for v in seg['line'])
            vec = (end[0] - cur_pos[0], end[1] - cur_pos[1], end[2] - cur_pos[2])
            vlen = math.sqrt(vec[0] ** 2 + vec[1] ** 2 + vec[2] ** 2)
            if vlen < 1e-9:
                continue
            unit_v = (vec[0] / vlen, vec[1] / vlen, vec[2] / vlen)
            if (
                out
                and 'line' in out[-1]
                and prev_vec is not None
                and sum(a * b for a, b in zip(prev_vec, unit_v)) > 1.0 - 1e-6
            ):
                out[-1] = {'line': [round(end[0], 6), round(end[1], 6), round(end[2], 6)]}
            else:
                out.append({'line': [round(end[0], 6), round(end[1], 6), round(end[2], 6)]})
                prev_start = cur_pos
                prev_vec = unit_v
            cur_pos = end
        else:
            out.append(seg)
            prev_vec = None
            if 'bezier' in seg:
                cur_pos = tuple(float(v) for v in seg['bezier'][2])
            elif 'arc' in seg:
                # Recompute exact position after arc via sample_path on prefix
                samples = sample_path({'segments': out, 'step': 2.0})
                cur_pos = samples[-1].point
    return out


def route_free_segment(
    request: CorridorRequest,
    space: Space,
    *,
    max_expansions: int = 2500,
    blocking_counts_out: dict[str, int] | None = None,
) -> RoutedCorridor:
    """Deterministic 3D obstacle-avoiding State-Lattice A* router from exact
    `request.start` to exact `request.goal`.

    - Retains exact non-2.5u start/goal coordinates, headings, slopes, and sections.
    - Uses calibrated surface grade & minimum turn-radius bounds.
    - Classifies failures cleanly into `invalid_constraint` vs `budget_exhausted`
      and populates `blocking_counts_out` for local undo / `priority_conflict` analysis.
    """
    limits = surface_limits(request.ball_kind, request.surface)
    max_climb = float(limits['max_climb_grade'])
    max_descend = float(limits['max_descend_grade'])
    min_radius = float(limits['min_curve_radius'])
    max_grade_sym = min(max_climb, max_descend)

    for label, slp in (('start_slope', request.start.slope), ('goal_slope', request.goal.slope)):
        err = validate_grade(request.ball_kind, request.surface, slp)
        if err:
            raise PlanFailure('invalid_constraint', f'{request.edge_id} ({label}): {err}')

    origin = request.start.pos3()
    ref_h = request.start.heading
    goal_local = _world_to_local(origin, ref_h, request.goal.pos3())
    goal_dir_local = _world_dir_to_local(ref_h, request.goal.heading)
    width = request.start.width
    margin = request.clearance_margin

    # Verify start & goal endpoints themselves do not lie inside static obstacles.
    for ep_label, ep_pose in (('start', request.start), ('goal', request.goal)):
        ep_box = _segment_box(ep_pose.pos3(), ep_pose.pos3(), width=width, margin=0.05)
        ep_hits = space.query([ep_box], ignore=request.ignore_owners)
        if ep_hits:
            if blocking_counts_out is not None:
                for h in ep_hits:
                    ow = str(h['owner'])
                    blocking_counts_out[ow] = blocking_counts_out.get(ow, 0) + 1
            raise PlanFailure(
                'invalid_constraint',
                f'{request.edge_id}: {ep_label} pose collides with {ep_hits[0]["owner"]!r}',
                details={'owner': ep_hits[0]['owner'], 'endpoint': ep_label},
            )

    S = float(request.grid_step)
    V = float(request.vert_step)
    # Snap turn radius up to a clean multiple of S >= min_radius so 90-degree turns land on lattice!
    R = max(min_radius, S)
    R = math.ceil(R / S) * S
    blocking_counts: dict[str, int] = {}

    def _finish_corridor(raw_segs: list[dict[str, Any]], expansions: int) -> RoutedCorridor:
        segs = _coalesce_path_segments(raw_segs)
        samples = sample_path({'segments': segs, 'step': 2.0})
        wpts = [_local_to_world(origin, ref_h, s.point) for s in samples]
        vols: list[Volume] = []
        owner = f'edge:{request.edge_id}'
        for a, b in zip(wpts, wpts[1:]):
            sbox = _segment_box(a, b, width=width, margin=0.25)
            vols.append(
                Volume(
                    owner=owner,
                    rule='routed corridor',
                    box=sbox,
                    source={'edge_id': request.edge_id},
                )
            )
        return RoutedCorridor(
            edge_id=request.edge_id,
            segments=segs,
            world_points=wpts,
            volumes=vols,
            expansions_used=expansions,
            width=width,
            end_pose=request.goal,
        )

    # Fast analytical direct cubic check first (exact non-grid / sloped direct join if obstacle-free!)
    if math.hypot(goal_local[0], goal_local[1]) <= max(45.0, 4.0 * R):
        direct_bez = _certify_cubic_segment(
            (0.0, 0.0, 0.0),
            (1.0, 0.0),
            request.start.slope,
            goal_local,
            goal_dir_local,
            request.goal.slope,
            min_radius=min_radius,
            max_grade=max_grade_sym,
        )
        if direct_bez is not None:
            wpts = _sample_cubic_world(origin, ref_h, (0.0, 0.0, 0.0), direct_bez, steps=14)
            if not _query_polyline_collisions(
                space,
                wpts,
                width=width,
                margin=margin,
                ignore_owners=request.ignore_owners,
                blocking_counts=blocking_counts,
            ):
                return _finish_corridor([{'bezier': direct_bez}], expansions=1)

    # Build initial lattice state(s): if start_slope != 0, emit certified smooth cubic
    # entry transition(s) onto the level lattice (straight OR curved left/right around
    # immediate forward obstacles, preserving exact start_slope to 1e-9!).
    init_entries: list[tuple[tuple[float, float, float], int, float, list[dict[str, Any]], float]] = []
    if abs(request.start.slope) > 1e-6:
        launch_candidates: list[tuple[tuple[float, float, float], int, float]] = [
            ((S, 0.0, 0.5 * request.start.slope * S), 0, S),
            ((2.0 * S, 0.0, 0.5 * request.start.slope * (2.0 * S)), 0, 2.0 * S),
            ((R, R, 0.5 * request.start.slope * (0.5 * math.pi * R)), 1, 0.5 * math.pi * R),
            ((R, -R, 0.5 * request.start.slope * (0.5 * math.pi * R)), 3, 0.5 * math.pi * R),
        ]
        for end_pt, end_h_idx, cost_est in launch_candidates:
            bez = _certify_cubic_segment(
                (0.0, 0.0, 0.0),
                (1.0, 0.0),
                request.start.slope,
                end_pt,
                _LOCAL_DIRS[end_h_idx],
                0.0,
                min_radius=min_radius,
                max_grade=max_grade_sym,
            )
            if bez is not None:
                wpts = _sample_cubic_world(origin, ref_h, (0.0, 0.0, 0.0), bez, steps=8)
                if not _query_polyline_collisions(
                    space,
                    wpts,
                    width=width,
                    margin=margin,
                    ignore_owners=request.ignore_owners,
                    blocking_counts=blocking_counts,
                ):
                    init_entries.append((end_pt, end_h_idx, 0.0, [{'bezier': bez}], cost_est))
        if not init_entries:
            if blocking_counts_out is not None:
                blocking_counts_out.update(blocking_counts)
            raise PlanFailure(
                'invalid_constraint',
                f'{request.edge_id}: cannot launch obstacle-free from start_slope={request.start.slope:g}',
                details={'blocking_owners': sorted(blocking_counts)},
            )
    else:
        init_entries.append(((0.0, 0.0, 0.0), 0, 0.0, [], 0.0))

    # Search bounds (conservative bounding box around start & goal + generous detour pad)
    detour_pad = max(60.0, 4.0 * R)
    f_lo = min(0.0, goal_local[0]) - detour_pad
    f_hi = max(0.0, goal_local[0]) + detour_pad
    r_lo = min(0.0, goal_local[1]) - detour_pad
    r_hi = max(0.0, goal_local[1]) + detour_pad
    u_lo = min(0.0, goal_local[2]) - max(25.0, 2.0 * V)
    u_hi = max(0.0, goal_local[2]) + max(25.0, 2.0 * V)

    def _state_key(
        pt: tuple[float, float, float], h_idx: int, slope: float
    ) -> tuple[int, int, int, int, int, str]:
        return (
            round(pt[0] / S),
            round(pt[2] / max(0.5, state_v)),
            round(pt[1] / S),
            h_idx,
            round(slope * 20.0),
            request.start.section,
        )

    def _heuristic(pt: tuple[float, float, float]) -> float:
        return math.hypot(goal_local[0] - pt[0], goal_local[1] - pt[1]) + 2.0 * abs(goal_local[2] - pt[2])

    # Allowed vertical step per straight move `S` (respecting calibrated grade!)
    # and per 90-degree arc length `pi/2 * R`.
    straight_dv = min(V, round(S * min(max_climb, max_descend) * 0.8, 4))
    straight_dus = [0.0]
    if straight_dv >= 0.25 and straight_dv / S <= max_climb + 1e-6:
        straight_dus.append(straight_dv)
    if straight_dv >= 0.25 and straight_dv / S <= max_descend + 1e-6:
        straight_dus.append(-straight_dv)

    arc_len = 0.5 * math.pi * R
    arc_dv = min(V, round(arc_len * min(max_climb, max_descend) * 0.8, 4))
    arc_dus = [0.0]
    if arc_dv >= 0.25 and arc_dv / arc_len <= max_climb + 1e-6:
        arc_dus.append(arc_dv)
    if arc_dv >= 0.25 and arc_dv / arc_len <= max_descend + 1e-6:
        arc_dus.append(-arc_dv)
    state_v = min(V, straight_dv if straight_dv >= 0.25 else V)

    # Priority queue: (f_cost, g_cost, state_key, seq, exact_pt, h_idx, slope, path_segments)
    heap: list[tuple[float, float, tuple, int, tuple[float, float, float], int, float, list[dict[str, Any]]]] = []
    best_g: dict[tuple, float] = {}
    seq = 0
    for pt0, h0, slp0, segs0, g0 in init_entries:
        sk0 = _state_key(pt0, h0, slp0)
        best_g[sk0] = g0
        heapq.heappush(heap, (round(g0 + _heuristic(pt0), 6), round(g0, 6), sk0, seq, pt0, h0, slp0, segs0))
        seq += 1

    expansions = 0
    close_window = max(35.0, 3.0 * R)

    while heap:
        if expansions >= max_expansions:
            if blocking_counts_out is not None:
                blocking_counts_out.update(blocking_counts)
            raise PlanFailure(
                'budget_exhausted',
                f'{request.edge_id}: node expansion budget exhausted ({expansions}/{max_expansions})',
                details={
                    'edge_id': request.edge_id,
                    'expansions_used': expansions,
                    'max_expansions': max_expansions,
                    'blocking_owners': sorted(blocking_counts),
                },
            )

        _fc, gc, sk, _seq, pt, h_idx, slp, path_segs = heapq.heappop(heap)
        if gc > best_g.get(sk, math.inf) + 1e-6:
            continue
        expansions += 1
        hvec = _LOCAL_DIRS[h_idx]

        # 1. Exact goal check OR certified analytical cubic closure to exact goal pose!
        horiz_to_goal = math.hypot(goal_local[0] - pt[0], goal_local[1] - pt[1])
        vert_to_goal = abs(goal_local[2] - pt[2])
        if (
            horiz_to_goal < 1e-4
            and vert_to_goal < 1e-4
            and (hvec[0] * goal_dir_local[0] + hvec[1] * goal_dir_local[1]) > 1.0 - 1e-5
            and abs(slp - request.goal.slope) < 1e-5
            and path_segs
        ):
            return _finish_corridor(path_segs, expansions)

        if 2.0 <= horiz_to_goal <= close_window:
            # Try straight exact closure first when colinear & zero-slope match
            dir_dot = hvec[0] * goal_dir_local[0] + hvec[1] * goal_dir_local[1]
            df, dr, du = goal_local[0] - pt[0], goal_local[1] - pt[1], goal_local[2] - pt[2]
            along_proj = df * hvec[0] + dr * hvec[1]
            side_proj = abs(-df * hvec[1] + dr * hvec[0])
            if (
                dir_dot > 1.0 - 1e-5
                and along_proj > 1.0
                and side_proj < 1e-4
                and abs(slp) < 1e-5
                and abs(request.goal.slope) < 1e-5
                and validate_grade(request.ball_kind, request.surface, du / along_proj) is None
            ):
                w_a = _local_to_world(origin, ref_h, pt)
                w_b = _local_to_world(origin, ref_h, goal_local)
                if not _query_polyline_collisions(
                    space,
                    [w_a, w_b],
                    width=width,
                    margin=margin,
                    ignore_owners=request.ignore_owners,
                    blocking_counts=blocking_counts,
                ):
                    return _finish_corridor(
                        path_segs + [{'line': [round(goal_local[0], 6), round(goal_local[1], 6), round(goal_local[2], 6)]}],
                        expansions,
                    )

            # General certified cubic Bézier closure (handles arbitrary non-2.5u goal & non-zero goal_slope!)
            bez_close = _certify_cubic_segment(
                pt,
                hvec,
                slp,
                goal_local,
                goal_dir_local,
                request.goal.slope,
                min_radius=min_radius,
                max_grade=max_grade_sym,
            )
            if bez_close is not None:
                wpts_close = _sample_cubic_world(origin, ref_h, pt, bez_close, steps=12)
                if not _query_polyline_collisions(
                    space,
                    wpts_close,
                    width=width,
                    margin=margin,
                    ignore_owners=request.ignore_owners,
                    blocking_counts=blocking_counts,
                ):
                    return _finish_corridor(path_segs + [{'bezier': bez_close}], expansions)

        # 2. Expand straight lattice steps
        for du in straight_dus:
            nxt = (pt[0] + hvec[0] * S, pt[1] + hvec[1] * S, pt[2] + du)
            if not (f_lo <= nxt[0] <= f_hi and r_lo <= nxt[1] <= r_hi and u_lo <= nxt[2] <= u_hi):
                continue
            nxt_slp = du / S
            # Keep level transitions smooth when chaining sloped segments vs curves
            if abs(du) > 1e-6 and abs(goal_local[2] - pt[2]) < 1e-4:
                continue
            nxt_key = _state_key(nxt, h_idx, 0.0 if abs(du) < 1e-6 else nxt_slp)
            step_cost = math.hypot(S, du) + (0.25 if abs(du) > 1e-6 else 0.0)
            cand_g = gc + step_cost
            if cand_g >= best_g.get(nxt_key, math.inf) - 1e-6:
                continue
            w_a = _local_to_world(origin, ref_h, pt)
            w_b = _local_to_world(origin, ref_h, nxt)
            if _query_polyline_collisions(
                space,
                [w_a, w_b],
                width=width,
                margin=margin,
                ignore_owners=request.ignore_owners,
                blocking_counts=blocking_counts,
            ):
                continue
            best_g[nxt_key] = cand_g
            seg = {'line': [round(nxt[0], 6), round(nxt[1], 6), round(nxt[2], 6)]}
            heapq.heappush(
                heap,
                (
                    round(cand_g + _heuristic(nxt), 6),
                    round(cand_g, 6),
                    nxt_key,
                    seq,
                    nxt,
                    h_idx,
                    0.0 if abs(du) < 1e-6 else nxt_slp,
                    path_segs + [seg],
                ),
            )
            seq += 1

        # 3. Expand 90-degree right (+1) and left (-1) lattice arcs (only from level or matching slope)
        for turn_sign in (1, -1):
            nxt_h_idx = (h_idx + turn_sign) % 4
            nhvec = _LOCAL_DIRS[nxt_h_idx]
            for du in arc_dus:
                if abs(du) > 1e-6 and abs(goal_local[2] - pt[2]) < 1e-4:
                    continue
                nxt = (
                    pt[0] + hvec[0] * R + nhvec[0] * R,
                    pt[1] + hvec[1] * R + nhvec[1] * R,
                    pt[2] + du,
                )
                if not (f_lo <= nxt[0] <= f_hi and r_lo <= nxt[1] <= r_hi and u_lo <= nxt[2] <= u_hi):
                    continue
                nxt_slp = du / arc_len
                nxt_key = _state_key(nxt, nxt_h_idx, 0.0 if abs(du) < 1e-6 else nxt_slp)
                step_cost = math.hypot(arc_len, du) + 1.5
                cand_g = gc + step_cost
                if cand_g >= best_g.get(nxt_key, math.inf) - 1e-6:
                    continue
                # Sample 6 points along the 90-degree arc for conservative Space check
                s_right = (-hvec[1], hvec[0])
                cx = pt[0] + turn_sign * R * s_right[0]
                cr = pt[1] + turn_sign * R * s_right[1]
                arc_wpts: list[tuple[float, float, float]] = []
                for k in range(7):
                    ang = turn_sign * (math.pi / 2.0) * (k / 6.0)
                    lp = (
                        cx + turn_sign * R * (math.sin(ang) * hvec[0] - math.cos(ang) * s_right[0]),
                        cr + turn_sign * R * (math.sin(ang) * hvec[1] - math.cos(ang) * s_right[1]),
                        pt[2] + du * (k / 6.0),
                    )
                    arc_wpts.append(_local_to_world(origin, ref_h, lp))
                if _query_polyline_collisions(
                    space,
                    arc_wpts,
                    width=width,
                    margin=margin,
                    ignore_owners=request.ignore_owners,
                    blocking_counts=blocking_counts,
                ):
                    continue
                best_g[nxt_key] = cand_g
                seg = {'arc': {'radius': R, 'angle': 90.0 * turn_sign, 'rise': round(du, 6)}}
                heapq.heappush(
                    heap,
                    (
                        round(cand_g + _heuristic(nxt), 6),
                        round(cand_g, 6),
                        nxt_key,
                        seq,
                        nxt,
                        nxt_h_idx,
                        0.0 if abs(du) < 1e-6 else nxt_slp,
                        path_segs + [seg],
                    ),
                )
                seq += 1

    if blocking_counts_out is not None:
        blocking_counts_out.update(blocking_counts)
    raise PlanFailure(
        'invalid_constraint',
        f'{request.edge_id}: no obstacle-free 3D path found within search bounds',
        details={
            'edge_id': request.edge_id,
            'expansions_used': expansions,
            'blocking_owners': sorted(blocking_counts),
        },
    )


def plan_corridor_set(
    requests: list[CorridorRequest],
    obstacles: list[tuple[str, tuple[float, float, float, float, float, float]]],
    *,
    max_expansions: int = 2500,
) -> tuple[dict[str, RoutedCorridor], list[dict[str, Any]]]:
    """Deterministically route multiple 3D corridors in canonical `(priority, edge_id)`
    order with ONE bounded deterministic local undo/re-route pass for bottlenecks
    and explicit 3-class failure classification."""
    ordered = sorted(requests, key=lambda r: (r.priority, r.edge_id))
    sorted_obs = sorted(obstacles, key=lambda o: o[0])

    def _build_static_space() -> Space:
        sp = Space()
        for oid, box in sorted_obs:
            sp.add(Volume(owner=f'obstacle:{oid}', rule='obstacle', box=box))
        return sp

    def _run_sequence(
        seq_reqs: list[CorridorRequest],
    ) -> tuple[dict[str, RoutedCorridor] | None, CorridorRequest | None, PlanFailure | None, dict[str, int]]:
        sp = _build_static_space()
        routed: dict[str, RoutedCorridor] = {}
        for req in seq_reqs:
            bcounts: dict[str, int] = {}
            try:
                res = route_free_segment(req, sp, max_expansions=max_expansions, blocking_counts_out=bcounts)
            except PlanFailure as err:
                return None, req, err, bcounts
            routed[req.edge_id] = res
            for v in res.volumes:
                sp.add(v)
        return routed, None, None, {}

    routed, failed_req, err, bcounts = _run_sequence(ordered)
    if routed is not None:
        return routed, []

    assert failed_req is not None and err is not None
    # Distinguish static constraint impossibility / budget exhaustion from multi-edge priority conflict!
    static_only = _build_static_space()
    try:
        route_free_segment(failed_req, static_only, max_expansions=max_expansions)
    except PlanFailure as solo_err:
        # Fails even completely alone against static obstacles (or hits budget alone).
        raise solo_err

    # Failed_req IS individually feasible alone -> check which earlier routed edge(s) blocked it!
    blocking_edges = sorted(
        (
            (-cnt, owner[len('edge:') :])
            for owner, cnt in bcounts.items()
            if owner.startswith('edge:')
        )
    )
    if not blocking_edges:
        # Could be budget exhausted because earlier edges narrowed the maze -> try moving ahead of previous edge
        idx_fail = ordered.index(failed_req)
        if idx_fail > 0:
            blocking_edges = [(0, ordered[idx_fail - 1].edge_id)]

    # Perform ONE deterministic local undo/re-route pass: move `failed_req` ahead of its
    # highest-conflict earlier blocker (and let the blocker re-route around `failed_req`!).
    reroute_log: list[dict[str, Any]] = []
    if blocking_edges:
        blocker_id = blocking_edges[0][1]
        idx_fail = next(i for i, r in enumerate(ordered) if r.edge_id == failed_req.edge_id)
        idx_block = next((i for i, r in enumerate(ordered) if r.edge_id == blocker_id), None)
        if idx_block is not None and idx_block < idx_fail:
            reordered = list(ordered)
            item = reordered.pop(idx_fail)
            reordered.insert(idx_block, item)
            routed2, failed2, err2, bcounts2 = _run_sequence(reordered)
            if routed2 is not None:
                reroute_log.append(
                    {
                        'action': 'local_undo_swap_priority',
                        'promoted_edge': failed_req.edge_id,
                        'yielded_edge': blocker_id,
                        'reason': 'earlier edge occupied unique bottleneck corridor',
                    }
                )
                return routed2, reroute_log

            # Still failed after 1-step local undo! Check if `failed2` is ALSO individually feasible:
            if failed2 is not None:
                try:
                    route_free_segment(failed2, _build_static_space(), max_expansions=max_expansions)
                except PlanFailure as solo2:
                    raise solo2
                raise PlanFailure(
                    'priority_conflict',
                    f'edges {failed_req.edge_id!r} and {blocker_id!r} are each individually feasible '
                    f'but mutually block each other even after local re-routing',
                    details={
                        'conflicting_edges': sorted({failed_req.edge_id, blocker_id, failed2.edge_id}),
                        'individually_feasible': True,
                        'local_undo_attempted': True,
                    },
                )

    if err.kind == 'budget_exhausted':
        raise err
    raise PlanFailure(
        'priority_conflict',
        f'edge {failed_req.edge_id!r} is individually feasible but blocked by earlier routed edges',
        details={
            'edge_id': failed_req.edge_id,
            'blocking_edges': [e for _, e in blocking_edges],
            'individually_feasible': True,
        },
    )


def _apply_validated_overrides(route: dict[str, Any], overrides: dict[str, dict[str, Any]]) -> None:
    """Apply stable-ID overrides to generated `route.json`, raising explicit
    `PlanFailure('invalid_constraint', ...)` on orphan IDs or conflicting edits
    (NEVER silently discarding or overwriting author overrides)."""
    if not overrides:
        return
    by_id: dict[str, dict[str, Any]] = {}

    def _collect(pieces: list[dict[str, Any]]) -> None:
        for p in pieces:
            pid = p.get('id')
            if isinstance(pid, str) and pid:
                by_id[pid] = p
            for br in p.get('branches', ()):
                _collect(br.get('route', ()))

    for sec in route.get('sectors', ()):
        _collect(sec)

    for entity_id in sorted(overrides):
        patch = overrides[entity_id]
        target = by_id.get(entity_id)
        if target is None:
            raise PlanFailure(
                'invalid_constraint',
                f'override conflict: piece {entity_id!r} does not exist in regenerated route; '
                f'update or remove the override instead of silently dropping it',
                details={'override_id': entity_id},
            )
        if (
            not isinstance(patch, dict)
            or set(patch) - {'set', 'remove'}
            or not isinstance(patch.get('set', {}), dict)
            or not isinstance(patch.get('remove', []), list)
        ):
            raise PlanFailure(
                'invalid_constraint',
                f'override conflict on {entity_id!r}: patch must contain only "set" and/or "remove"',
                details={'override_id': entity_id},
            )
        assigned = patch.get('set', {})
        removed = patch.get('remove', [])
        if set(assigned) & set(removed):
            raise PlanFailure(
                'invalid_constraint',
                f'override conflict on {entity_id!r}: overlapping set/remove keys',
                details={'override_id': entity_id},
            )
        edited = copy.deepcopy(target)
        for k in removed:
            edited.pop(k, None)
        edited.update(copy.deepcopy(assigned))
        try:
            editing.validate_edit(target, edited)
        except ValueError as err:
            raise PlanFailure(
                'invalid_constraint',
                f'override conflict on {entity_id!r}: {err}',
                details={'override_id': entity_id},
            ) from err
        target.clear()
        target.update(edited)


def _build_branch_piece_from_edge(
    edge: EdgeSpec,
    graph: CanonicalGraph,
    side: str,
    source_map: dict[str, dict[str, str]],
) -> dict[str, Any]:
    """Emit a standard Phase 2A/2B branch spec from a topology EdgeSpec."""
    src_node = graph.nodes[edge.src]
    p = edge.params
    br: dict[str, Any] = {
        'id': edge.edge_id,
        'side': side,
        'role': edge.role,
        'deck': src_node.deck,
    }
    if 'end_mode' in p:
        br['end_mode'] = p['end_mode']
    if 'rise' in p:
        br['rise'] = float(p['rise'])

    route_pieces: list[dict[str, Any]] = []
    if edge.role == 'alt_main':
        br['to'] = edge.dst
        out_len = float(p.get('out_length', 15.0))
        mid_len = float(p.get('mid_length', 40.0))
        in_len = float(p.get('in_length', out_len))
        turn_back = 'left' if side == 'right' else 'right'
        route_pieces = [
            {'id': f'{edge.edge_id}__out', 'deck': src_node.deck, 'road': out_len},
            {'id': f'{edge.edge_id}__t1', 'deck': src_node.deck, 'turn': turn_back},
            {'id': f'{edge.edge_id}__mid', 'deck': src_node.deck, 'road': mid_len},
            {'id': f'{edge.edge_id}__t2', 'deck': src_node.deck, 'turn': turn_back},
            {'id': f'{edge.edge_id}__in', 'deck': src_node.deck, 'road': in_len},
        ]
    elif edge.role == 'optional' and edge.kind == 'trafo_alcove':
        br['end_mode'] = 'deadend'
        trafo_kind = str(p.get('trafo', 'Stone')).capitalize()
        route_pieces = [
            {'id': f'{edge.edge_id}__r1', 'deck': src_node.deck, 'road': float(p.get('approach', 5.0))},
            {'id': f'{edge.edge_id}__trafo', 'deck': src_node.deck, 'trafo': trafo_kind},
            {'id': f'{edge.edge_id}__pad', 'deck': src_node.deck, 'area': list(p.get('turnaround', [15, 15]))},
        ]
    elif edge.role == 'decoy_deadend':
        br['end_mode'] = 'deadend'
        br['end_wall_offset'] = float(p.get('end_wall_offset', -3.0))
        chamber = list(p.get('chamber', [25, 15]))
        blocks = list(p.get('blocks', [[17.5, -2.5, 5.0], [17.5, 2.5, 5.0]]))
        route_pieces = [
            {'id': f'{edge.edge_id}__road', 'deck': src_node.deck, 'road': float(p.get('approach', 10.0))},
            {
                'id': f'{edge.edge_id}__chamber',
                'deck': src_node.deck,
                'area': chamber,
                'blocks': blocks,
            },
        ]
    elif edge.role == 'decoy_trap':
        br['end_mode'] = 'trap'
        br['trap_mode'] = str(p.get('trap_mode', 'death'))
        if 'recovery_strategy' in p:
            br['recovery_strategy'] = str(p['recovery_strategy'])
        route_pieces = [
            {'id': f'{edge.edge_id}__road', 'deck': src_node.deck, 'road': float(p.get('approach', 5.0))},
            {'id': f'{edge.edge_id}__rail', 'deck': src_node.deck, 'rail': float(p.get('rail_length', 15.0))},
        ]
    elif edge.role == 'decoy_gate':
        br['end_mode'] = 'gate'
        gate_piece_id = f'{edge.edge_id}__gate'
        br['gate'] = {
            'kind': str(p.get('gate_kind', 'ball_kind')),
            'blocked_ball': str(p.get('blocked_ball', 'Stone')).capitalize(),
            'allowed_ball': str(p.get('allowed_ball', 'Wood')).capitalize(),
            'gate_piece': gate_piece_id,
        }
        route_pieces = [
            {'id': f'{edge.edge_id}__near', 'deck': src_node.deck, 'road': float(p.get('approach', 10.0))},
            {'id': gate_piece_id, 'deck': src_node.deck, 'module': str(p.get('module', 'P_Modul_29'))},
            {'id': f'{edge.edge_id}__far', 'deck': src_node.deck, 'road': float(p.get('far_length', 15.0))},
        ]
    elif edge.role == 'decoy_loopback':
        br['end_mode'] = 'loopback'
        drop_h = float(p.get('drop', 15.0))
        if p.get('drop_onto_target'):
            br['landing'] = dict(
                p.get(
                    'landing',
                    {
                        'sector': src_node.sector,
                        'radius': float(p.get('landing_radius', 5.0)),
                    },
                )
            )
            route_pieces = [
                {'id': f'{edge.edge_id}__lip', 'deck': src_node.deck, 'road': float(p.get('lip', 5.0))},
            ]
        else:
            # Self-contained vertical one-way drop-back chute (upper entry road -> drop_shaft ->
            # lower landing + exit road) so landing, reverse-climb wall, and scoped keepout
            # are 100% geometrically guaranteed in live IVP.
            land_deck = graph.nodes[edge.dst].deck if edge.dst else (src_node.deck - 1)
            if edge.dst and edge.dst in graph.nodes:
                drop_h = graph.decks[src_node.deck].y - graph.decks[land_deck].y
            br['landing'] = {
                'sector': src_node.sector,
                'radius': float(p.get('landing_radius', 5.5)),
                'min_stable_frames': int(p.get('min_stable_frames', 15)),
            }
            route_pieces = [
                {'id': f'{edge.edge_id}__entry', 'deck': src_node.deck, 'road': float(p.get('approach', 10.0))},
                {
                    'id': f'{edge.edge_id}__drop',
                    'deck': land_deck,
                    'drop_shaft': {
                        'drop': drop_h,
                        'lip': float(p.get('lip', 5.0)),
                        'gap': 0.0,
                        'landing': list(p.get('landing_area', [15, 15])),
                        'landing_radius': float(p.get('landing_radius', 4.5)),
                    },
                    'exit': 'straight',
                },
                {'id': f'{edge.edge_id}__post', 'deck': land_deck, 'road': float(p.get('post_length', 15.0))},
            ]
    else:
        raise PlanFailure(
            'invalid_constraint',
            f'edge {edge.edge_id!r}: unsupported branch role/kind ({edge.role}, {edge.kind})',
        )

    for rp in route_pieces:
        source_map[rp['id']] = {'graph_kind': 'edge', 'graph_id': edge.edge_id, 'role': edge.role}
    br['route'] = route_pieces
    return br


def plan_level_graph(
    source: dict[str, Any] | Path,
    *,
    max_expansions: int = 2500,
    verify_exact: bool = True,
) -> PlanResult:
    """Compile a canonical `level_graph.json` into a single standard `route.json`.

    Performs:
      1. Canonical order-independent graph loading & calibration checks.
      2. 3D obstacle-avoiding routing (with 1-step local undo/re-route) for any
         explicit `routed_3d` edges and canonical topology assembly for multi-deck
         hubs, vertical transitions, and all 4 decoy classes.
      3. Validated stable-ID override application (erroring on conflicts).
      4. Post-emission exact compiler verification (`Layout` zero open connections,
         `clashes == []`, and CP 6.5u proximity sweep check).
    """
    graph = load_level_graph(source)
    ident = planner_identity()
    source_map: dict[str, dict[str, str]] = {}
    reroute_log: list[dict[str, Any]] = []
    routed_corridors: dict[str, RoutedCorridor] = {}

    # Check if this graph contains explicit-pose `routed_3d` edges to solve jointly!
    routed_edges = [e for e in graph.edges if e.kind == 'routed_3d']
    if routed_edges:
        # Resolve exact start/goal poses for each `routed_3d` edge from its endpoint nodes.
        corridor_reqs: list[CorridorRequest] = []
        for e in routed_edges:
            sn = graph.nodes[e.src]
            dn = graph.nodes[e.dst] if e.dst is not None else None
            if dn is None or sn.position is None or dn.position is None:
                raise PlanFailure(
                    'invalid_constraint',
                    f'routed_3d edge {e.edge_id!r} requires explicit source and target node positions',
                )
            sh = sn.heading or HEADINGS[graph.start_heading]
            dh = dn.heading or sh
            corridor_reqs.append(
                CorridorRequest(
                    edge_id=e.edge_id,
                    priority=e.priority,
                    start=PortPose(sn.position[0], sn.position[1], sn.position[2], sh, slope=sn.slope),
                    goal=PortPose(dn.position[0], dn.position[1], dn.position[2], dh, slope=dn.slope),
                    ball_kind=e.ball,
                    surface=e.surface,
                    grid_step=float(e.params.get('grid_step', 5.0)),
                    vert_step=float(e.params.get('vert_step', 2.5)),
                    clearance_margin=float(e.params.get('clearance_margin', 0.5)),
                )
            )
        obs_list = [(o.obstacle_id, o.box) for o in graph.obstacles]
        routed_corridors, reroute_log = plan_corridor_set(
            corridor_reqs, obs_list, max_expansions=max_expansions
        )

    # Assemble canonical sectors list for standard `schema_version: 1` `route.json`.
    sectors_out: list[list[dict[str, Any]]] = []
    edges_by_src: dict[str, list[EdgeSpec]] = {}
    for e in graph.edges:
        edges_by_src.setdefault(e.src, []).append(e)

    # Track loopback branches whose lower-deck landing coordinates should be bound
    # directly from the laid-out lower deck node once the main spine is known.
    pending_loopbacks: list[tuple[dict[str, Any], str]] = []

    for sec_num in graph.sector_numbers():
        sec_nodes = graph.ordered_sector_nodes(sec_num)
        sec_pieces: list[dict[str, Any]] = []
        for idx_n, node in enumerate(sec_nodes):
            # Emit hub/chamber/trafo node itself
            if node.kind == 'hub':
                area_piece: dict[str, Any] = {
                    'id': node.node_id,
                    'name': node.node_id,
                    'deck': node.deck,
                    'area': [node.area[0], node.area[1]],
                    'exit': node.exit,
                }
                if node.blocks:
                    area_piece['blocks'] = [list(b) for b in node.blocks]
                # Attach deterministic non-main branches leaving this hub
                branch_edges = sorted(
                    (e for e in edges_by_src.get(node.node_id, ()) if e.role != 'main'),
                    key=lambda e: (e.priority, e.edge_id),
                )
                if branch_edges:
                    used_sides = {node.exit}
                    free_cycle = [s for s in ('left', 'right', 'straight') if s not in used_sides]
                    branches_list: list[dict[str, Any]] = []
                    for be in branch_edges:
                        side = be.side
                        if side is None:
                            if not free_cycle:
                                raise PlanFailure(
                                    'invalid_constraint',
                                    f'node {node.node_id!r} has no free side left for branch {be.edge_id!r}',
                                )
                            side = free_cycle.pop(0)
                        elif side in used_sides:
                            raise PlanFailure(
                                'invalid_constraint',
                                f'node {node.node_id!r}: side {side!r} already occupied before branch {be.edge_id!r}',
                            )
                        else:
                            used_sides.add(side)
                            if side in free_cycle:
                                free_cycle.remove(side)
                        br_obj = _build_branch_piece_from_edge(be, graph, side, source_map)
                        if be.role == 'decoy_loopback':
                            pending_loopbacks.append((br_obj, be.dst or '', bool(be.params.get('drop_onto_target'))))
                        branches_list.append(br_obj)
                    area_piece['branches'] = branches_list
                source_map[node.node_id] = {'graph_kind': 'node', 'graph_id': node.node_id}
                sec_pieces.append(area_piece)
            elif node.kind == 'trafo' and node.trafo is not None:
                sec_pieces.append({'id': node.node_id, 'deck': node.deck, 'trafo': node.trafo})
                source_map[node.node_id] = {'graph_kind': 'node', 'graph_id': node.node_id}

            # Emit outgoing main edge from this node (canonical single main spine per sector)
            main_edges = [
                e for e in edges_by_src.get(node.node_id, ()) if e.role == 'main' and e.sector == sec_num
            ]
            if len(main_edges) > 1:
                raise PlanFailure(
                    'invalid_constraint',
                    f'node {node.node_id!r} has multiple main edges {[e.edge_id for e in main_edges]}',
                )
            if main_edges:
                me = main_edges[0]
                p = me.params
                if me.kind == 'road':
                    rp: dict[str, Any] = {
                        'id': me.edge_id,
                        'deck': node.deck,
                        'road': float(p.get('length', 15.0)),
                    }
                    if 'width' in p:
                        rp['width'] = p['width']
                    if 'drop' in p:
                        rp['drop'] = float(p['drop'])
                    if 'railings' in p:
                        rp['railings'] = p['railings']
                    sec_pieces.append(rp)
                    source_map[me.edge_id] = {'graph_kind': 'edge', 'graph_id': me.edge_id, 'role': 'main'}
                    # Optional inline turns / dogleg sequence when specified on a road spine connector
                    for k_sub, sub in enumerate(p.get('steps', ())):
                        sub_id = f'{me.edge_id}__s{k_sub}'
                        sub_piece = {'id': sub_id, 'deck': node.deck, **sub}
                        sec_pieces.append(sub_piece)
                        source_map[sub_id] = {'graph_kind': 'edge', 'graph_id': me.edge_id, 'role': 'main'}
                elif me.kind == 'routed_3d':
                    rc = routed_corridors[me.edge_id]
                    fp_piece: dict[str, Any] = {
                        'id': me.edge_id,
                        'deck': node.deck,
                        'floor_path': {
                            'segments': rc.segments,
                            'width': rc.width,
                            'section': 'v',
                        },
                    }
                    sec_pieces.append(fp_piece)
                    source_map[me.edge_id] = {'graph_kind': 'edge', 'graph_id': me.edge_id, 'role': 'main'}
                elif me.kind == 'drop_shaft':
                    dst_node = graph.nodes[me.dst] if me.dst else node
                    drop_val = (
                        graph.decks[node.deck].y - graph.decks[dst_node.deck].y
                        if me.dst
                        else float(p.get('drop', 15.0))
                    )
                    ds_piece: dict[str, Any] = {
                        'id': me.edge_id,
                        'deck': dst_node.deck,
                        'drop_shaft': {
                            'drop': drop_val,
                            'lip': float(p.get('lip', 5.0)),
                            'gap': float(p.get('gap', 0.0)),
                            'landing': list(p.get('landing', [15, 15])),
                            'landing_radius': float(p.get('landing_radius', 4.5)),
                        },
                        'exit': str(p.get('exit', 'straight')),
                    }
                    sec_pieces.append(ds_piece)
                    source_map[me.edge_id] = {'graph_kind': 'edge', 'graph_id': me.edge_id, 'role': 'main'}
                    for k_sub, sub in enumerate(p.get('after_steps', ())):
                        sub_id = f'{me.edge_id}__after{k_sub}'
                        sec_pieces.append({'id': sub_id, 'deck': dst_node.deck, **sub})
                        source_map[sub_id] = {'graph_kind': 'edge', 'graph_id': me.edge_id, 'role': 'main'}
                elif me.kind == 'fan_shaft':
                    fs_piece: dict[str, Any] = {
                        'id': me.edge_id,
                        'deck': node.deck,
                        'fan_shaft': {
                            'area': list(p.get('area', [15, 15])),
                            'rise': float(p.get('rise', 15.0)),
                            'fan_at': list(p.get('fan_at', [7.5, 0.0])),
                        },
                        'exit': str(p.get('exit', 'straight')),
                    }
                    sec_pieces.append(fs_piece)
                    source_map[me.edge_id] = {'graph_kind': 'edge', 'graph_id': me.edge_id, 'role': 'main'}
                elif me.kind == 'helix':
                    hx_piece: dict[str, Any] = {
                        'id': me.edge_id,
                        'deck': node.deck,
                        'helix': {
                            'radius': float(p.get('radius', 14.0)),
                            'turns': float(p.get('turns', 1.0)),
                            'pitch': float(p.get('pitch', -15.0)),
                            'direction': str(p.get('direction', 'right')),
                            'surface': str(p.get('surface', 'floor')),
                        },
                    }
                    sec_pieces.append(hx_piece)
                    source_map[me.edge_id] = {'graph_kind': 'edge', 'graph_id': me.edge_id, 'role': 'main'}
                elif me.kind == 'switchback':
                    sb_piece: dict[str, Any] = {
                        'id': me.edge_id,
                        'deck': node.deck,
                        'switchback': {
                            'legs': int(p.get('legs', 3)),
                            'leg_length': float(p.get('leg_length', 25.0)),
                            'leg_rise': float(p.get('leg_rise', 7.0)),
                            'turn': str(p.get('turn', 'right')),
                            'gap': float(p.get('gap', 5.0)),
                        },
                    }
                    sec_pieces.append(sb_piece)
                    source_map[me.edge_id] = {'graph_kind': 'edge', 'graph_id': me.edge_id, 'role': 'main'}

        if sec_pieces:
            sectors_out.append(sec_pieces)

    route_out: dict[str, Any] = {
        'schema_version': 1,
        'name': graph.name,
        'start': {'x': graph.start_x, 'z': graph.start_z, 'heading': graph.start_heading},
        'death_zones': copy.deepcopy(graph.death_zones),
        'sectors': sectors_out,
        'planner_meta': {
            **ident,
            'graph_sha256': graph.graph_sha256,
            'source_map': {k: source_map[k] for k in sorted(source_map)},
            'reroute_log': reroute_log,
        },
    }

    # Resolve `decoy_loopback` branches' exact compiled lower-deck landing center &
    # post-landing crossing point directly from Layout geometry!
    if pending_loopbacks:
        pre_layout = Layout(route_out)
        seg_by_name = {s['name']: s for s in pre_layout.main_segments if s.get('name')}
        br_by_id = {b['branch_id']: b for b in pre_layout.branch_records}
        for br_obj, dst_name, drop_onto_target in pending_loopbacks:
            if drop_onto_target and dst_name in seg_by_name:
                target_seg = seg_by_name[dst_name]
                sp, ep = target_seg['start_pos'], target_seg['end_pos']
                cx = round((sp[0] + ep[0]) / 2.0, 4)
                cy = round(sp[1] - RISE, 4)
                cz = round((sp[2] + ep[2]) / 2.0, 4)
                hdg = target_seg['end_heading']
                br_obj['landing']['center'] = [cx, cy, cz]
                br_obj['landing']['post_landing_point'] = [
                    round(cx + hdg[0] * 10.0, 4),
                    cy,
                    round(cz + hdg[1] * 10.0, 4),
                ]
            else:
                rec = br_by_id.get(br_obj['id'])
                if rec is not None:
                    drop_p = next((p for p in rec['pieces'] if p['what'] == 'drop_shaft'), None)
                    post_p = rec['pieces'][-1]
                    if drop_p is not None:
                        # Landing center lies half a landing area back from drop_shaft's exit_pos
                        ep = drop_p['end_pos']
                        hdg = drop_p['end_heading']
                        cx = round(ep[0] - hdg[0] * 7.5, 4)
                        cy = round(ep[1] - RISE, 4)
                        cz = round(ep[2] - hdg[1] * 7.5, 4)
                        post_mid_x = round((post_p['start_pos'][0] + post_p['end_pos'][0]) / 2.0, 4)
                        post_mid_z = round((post_p['start_pos'][2] + post_p['end_pos'][2]) / 2.0, 4)
                        br_obj['landing']['center'] = [cx, cy, cz]
                        br_obj['landing']['post_landing_point'] = [post_mid_x, cy, post_mid_z]

    # Apply validated author overrides (failing explicitly on orphan or incompatible patches!)
    _apply_validated_overrides(route_out, graph.overrides)

    # Tier-2 Exact Compiler Referee: never trust coarse `Space` screening alone!
    if verify_exact:
        lay = Layout(route_out)
        if lay.open_connections:
            raise PlanFailure(
                'invalid_constraint',
                f'planned route has {len(lay.open_connections)} disconnected port seam(s): '
                f'{lay.open_connections[0]}',
                details={'open_connections': lay.open_connections},
            )
        with tempfile.TemporaryDirectory(prefix='plan-exact-check-') as tmp:
            kinds = sorted(
                {k for k, _, _ in lay.elements} | {k for k, _, _, _ in lay.modules}
            )
            mods = [k for k, _, _, _ in lay.modules + lay.module_floors]
            assets = Assets(Path(tmp), kinds, mods, None)
            clash_hits = clashes(lay, assets)
            if clash_hits:
                raise PlanFailure(
                    'invalid_constraint',
                    f'planned route failed exact clash check: {clash_hits[0]}',
                    details={'clashes': clash_hits},
                )
        if lay.has_phase2a_routes:
            try:
                compile_routes_witness(route_out, lay, fail_on_hazard=True)
            except ValueError as err:
                raise PlanFailure(
                    'invalid_constraint',
                    f'planned route failed exact CP/finish proximity sweep: {err}',
                ) from err

    return PlanResult(
        route=route_out,
        graph_sha256=graph.graph_sha256,
        planner_meta=route_out['planner_meta'],
        corridors=routed_corridors,
        reroute_log=reroute_log,
    )
