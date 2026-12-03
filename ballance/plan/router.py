"""Deterministic 3D obstacle-avoiding state-lattice A* corridor router.

For whole-graph `level_graph.json` -> `route.json` compilation (`plan_level_graph`,
`PlanResult`), import from `ballance.plan` or `ballance.plan.compiler`.

Key guarantees:
  1. Exact local-origin & port-pose preservation: 2.5u/5.0u lattices are used
     strictly as coarse search indices; start/goal poses keep exact floating-point
     positions (e.g. non-2.5u start exit X=12.39), headings, slopes, and sections
     verified via `ports.connect()` with zero cracks.
  2. Conservative `core.space.Space` screening during A* search with cubic Hermite
     radius/grade certification via `ballance.route.endpoint.certify`.
  3. Bounded budget + 1-step deterministic local undo/re-route for bottlenecks +
     explicit 3-class failure diagnostics (`invalid_constraint`,
     `priority_conflict`, `budget_exhausted`).
"""

from __future__ import annotations

import heapq
import math
from dataclasses import dataclass, replace
from typing import Any

from ..core.geometry import at, right_of
from ..core.path import sample_path
from ..core.space import Space, Volume
from ..core.types import Pose3D
from ..game.catalog import CAMERA_DIRECTIONS
from ..game.measures import BALL_RADIUS, CLASH_HEADROOM
from ..kit.floors import NARROW, RISE, WALL
from ..route import endpoint
from .archetypes import PLAN_CATALOG, RouterProfile
from .calibration import surface_limits, validate_grade
from .graph import PlanFailure

_CAMERA_OFFSET_LIST: tuple[tuple[float, float, float], ...] = tuple(CAMERA_DIRECTIONS.values())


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

    def to_pose3d(self) -> Pose3D:
        return Pose3D(position=(self.x, self.y, self.z), heading=self.heading, grade=self.slope)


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
    sightline_penalty: float = 0.0
    forbid_blind_spots: bool = False
    sightline_targets: tuple[tuple[float, float, float], ...] = ()


@dataclass
class RoutedCorridor:
    edge_id: str
    segments: list[dict[str, Any]]
    world_points: list[tuple[float, float, float]]
    volumes: list[Volume]
    expansions_used: int
    width: float
    end_pose: PortPose
    sightline_hits: int = 0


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
        if endpoint.certify(controls, min_radius, max_grade):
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


def _ray_hits_box(
    origin: tuple[float, float, float],
    offset: tuple[float, float, float],
    box: tuple[float, float, float, float, float, float],
    t_lo: float = 0.05,
    t_hi: float = 0.95,
) -> bool:
    """Slab intersection test for `P(t) = origin + t * offset` over `t in [t_lo, t_hi]`."""
    bx0, bx1, by0, by1, bz0, bz1 = box
    lo, hi = t_lo, t_hi
    for coord, d, b0, b1 in (
        (origin[0], offset[0], bx0, bx1),
        (origin[1], offset[1], by0, by1),
        (origin[2], offset[2], bz0, bz1),
    ):
        if abs(d) < 1e-9:
            if coord < b0 or coord > b1:
                return False
        else:
            inv = 1.0 / d
            t1 = (b0 - coord) * inv
            t2 = (b1 - coord) * inv
            if t1 > t2:
                t1, t2 = t2, t1
            if t1 > lo:
                lo = t1
            if t2 < hi:
                hi = t2
            if lo > hi:
                return False
    return lo <= hi


def _polyline_deck_boxes(
    wpts: list[tuple[float, float, float]],
    width: float,
) -> list[tuple[float, float, float, float, float, float]]:
    hw = 0.5 * width + BALL_RADIUS
    out: list[tuple[float, float, float, float, float, float]] = []
    for a, b in zip(wpts, wpts[1:]):
        out.append(
            (
                min(a[0], b[0]) - hw,
                max(a[0], b[0]) + hw,
                min(a[1], b[1]) - WALL,
                max(a[1], b[1]) + 0.5,
                min(a[2], b[2]) - hw,
                max(a[2], b[2]) + hw,
            )
        )
    return out


def _compute_base_sightline_masks(
    targets: tuple[tuple[float, float, float], ...],
    space: Space,
    ignore_owners: tuple[str, ...],
) -> list[int]:
    """Precompute bitmask of 4 camera directions already blocked by static/routed `space`."""
    ignored = set(ignore_owners)
    boxes = [v.box for v in getattr(space, 'volumes', ()) if v.owner not in ignored]
    masks: list[int] = []
    for tx, ty, tz in targets:
        origin = (tx, ty + BALL_RADIUS, tz)
        mask = 0
        for d_i, off in enumerate(_CAMERA_OFFSET_LIST):
            if any(_ray_hits_box(origin, off, b) for b in boxes):
                mask |= 1 << d_i
        masks.append(mask)
    return masks


def _evaluate_polyline_sightlines(
    wpts: list[tuple[float, float, float]],
    width: float,
    targets: tuple[tuple[float, float, float], ...],
    base_masks: list[int],
) -> tuple[int, bool]:
    """Return `(blocked_direction_hits, creates_four_way_blind_spot)` over lower `targets`."""
    if not targets or len(wpts) < 2:
        return 0, False
    seg_boxes = _polyline_deck_boxes(wpts, width)
    max_y = max(b[3] for b in seg_boxes)
    min_y = min(b[2] for b in seg_boxes)
    all_four = (1 << len(_CAMERA_OFFSET_LIST)) - 1
    hits = 0
    creates_blind = False
    for (tx, ty, tz), base_mask in zip(targets, base_masks):
        # Camera ray spans `y in [ty + 1, ty + 36]`; ignore targets outside vertical cone.
        if max_y <= ty + 2.0 or min_y >= ty + 37.0:
            continue
        origin = (tx, ty + BALL_RADIUS, tz)
        add_mask = 0
        for d_i, off in enumerate(_CAMERA_OFFSET_LIST):
            if any(_ray_hits_box(origin, off, b) for b in seg_boxes):
                add_mask |= 1 << d_i
                hits += 1
        if add_mask and ((base_mask | add_mask) == all_four):
            creates_blind = True
    return hits, creates_blind


def route_free_segment(
    request: CorridorRequest,
    space: Space,
    *,
    max_expansions: int = 2500,
    blocking_counts_out: dict[str, int] | None = None,
    profile: RouterProfile | None = None,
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

    sightline_penalty = max(0.0, float(request.sightline_penalty))
    active_targets = tuple(request.sightline_targets)
    sightline_active = bool(active_targets and (sightline_penalty > 0.0 or request.forbid_blind_spots))
    base_sightline_masks = (
        _compute_base_sightline_masks(active_targets, space, request.ignore_owners)
        if sightline_active
        else []
    )

    def _sightline_eval(wpts: list[tuple[float, float, float]]) -> tuple[int, bool]:
        if not sightline_active:
            return 0, False
        return _evaluate_polyline_sightlines(wpts, width, active_targets, base_sightline_masks)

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
        eval_masks = base_sightline_masks if base_sightline_masks else [0] * len(active_targets)
        final_hits = (
            _evaluate_polyline_sightlines(wpts, width, active_targets, eval_masks)[0]
            if active_targets
            else 0
        )
        return RoutedCorridor(
            edge_id=request.edge_id,
            segments=segs,
            world_points=wpts,
            volumes=vols,
            expansions_used=expansions,
            width=width,
            end_pose=request.goal,
            sightline_hits=final_hits,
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
                direct_hits, direct_blind = _sightline_eval(wpts)
                if not (direct_blind and request.forbid_blind_spots) and (
                    not sightline_active or direct_hits == 0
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

    # Search bounds (conservative bounding box around start & goal + profile detour pad)
    active_profile = PLAN_CATALOG.router_profile if profile is None else profile
    detour_pad = max(active_profile.detour_window, 4.0 * R)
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
        return math.hypot(goal_local[0] - pt[0], goal_local[1] - pt[1]) + (
            active_profile.vertical_heuristic_weight * abs(goal_local[2] - pt[2])
        )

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
    close_window = max(active_profile.close_window, 3.0 * R)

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
        if sk == ('__GOAL__',):
            return _finish_corridor(path_segs, expansions)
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
                    close_hits, close_blind = _sightline_eval([w_a, w_b])
                    if not (close_blind and request.forbid_blind_spots):
                        cand_segs = path_segs + [
                            {'line': [round(goal_local[0], 6), round(goal_local[1], 6), round(goal_local[2], 6)]}
                        ]
                        if not sightline_active or close_hits == 0:
                            return _finish_corridor(cand_segs, expansions)
                        goal_g = gc + math.hypot(along_proj, du) + close_hits * sightline_penalty
                        goal_sk = ('__GOAL__',)
                        if goal_g < best_g.get(goal_sk, math.inf) - 1e-6:
                            best_g[goal_sk] = goal_g
                            heapq.heappush(
                                heap,
                                (round(goal_g, 6), round(goal_g, 6), goal_sk, seq, goal_local, h_idx, slp, cand_segs),
                            )
                            seq += 1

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
                    close_hits, close_blind = _sightline_eval(wpts_close)
                    if not (close_blind and request.forbid_blind_spots):
                        cand_segs = path_segs + [{'bezier': bez_close}]
                        if not sightline_active or close_hits == 0:
                            return _finish_corridor(cand_segs, expansions)
                        arc_dist = math.hypot(horiz_to_goal, vert_to_goal)
                        goal_g = gc + arc_dist + close_hits * sightline_penalty
                        goal_sk = ('__GOAL__',)
                        if goal_g < best_g.get(goal_sk, math.inf) - 1e-6:
                            best_g[goal_sk] = goal_g
                            heapq.heappush(
                                heap,
                                (round(goal_g, 6), round(goal_g, 6), goal_sk, seq, goal_local, h_idx, slp, cand_segs),
                            )
                            seq += 1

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
            base_step_cost = math.hypot(S, du) + (0.25 if abs(du) > 1e-6 else 0.0)
            if gc + base_step_cost >= best_g.get(nxt_key, math.inf) - 1e-6:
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
            sl_hits, sl_blind = _sightline_eval([w_a, w_b])
            if sl_blind and request.forbid_blind_spots:
                continue
            cand_g = gc + base_step_cost + sl_hits * sightline_penalty
            if cand_g >= best_g.get(nxt_key, math.inf) - 1e-6:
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
                base_step_cost = math.hypot(arc_len, du) + 1.5
                if gc + base_step_cost >= best_g.get(nxt_key, math.inf) - 1e-6:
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
                sl_hits, sl_blind = _sightline_eval(arc_wpts)
                if sl_blind and request.forbid_blind_spots:
                    continue
                cand_g = gc + base_step_cost + sl_hits * sightline_penalty
                if cand_g >= best_g.get(nxt_key, math.inf) - 1e-6:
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
        accumulated_targets: list[tuple[float, float, float]] = []
        for req in seq_reqs:
            bcounts: dict[str, int] = {}
            eff_req = req
            if (req.sightline_penalty > 0.0 or req.forbid_blind_spots) and accumulated_targets:
                merged_targets = tuple(req.sightline_targets) + tuple(accumulated_targets)
                eff_req = replace(req, sightline_targets=merged_targets)
            try:
                res = route_free_segment(eff_req, sp, max_expansions=max_expansions, blocking_counts_out=bcounts)
            except PlanFailure as err:
                return None, req, err, bcounts
            routed[req.edge_id] = res
            for v in res.volumes:
                sp.add(v)
            # Sample every ~2nd point (4u spacing) as lower-deck sightline targets for subsequent upper corridors.
            accumulated_targets.extend(res.world_points[::2])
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
