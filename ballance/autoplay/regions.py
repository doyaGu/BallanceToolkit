"""Whole-level static topology helpers: cross-sector ball DP, rolling SCCs, shortcut proposals,
counterfactual mechanism diagnostics, and verified replay corridor/cost exports."""

from __future__ import annotations

import math
from collections import defaultdict
from collections.abc import Collection, Sequence
from dataclasses import dataclass, field

import numpy as np

try:
    from scipy.sparse import csr_matrix as _csr_matrix
    from scipy.sparse.csgraph import connected_components as _csgraph_scc
    from scipy.spatial import cKDTree as _cKDTree
    _HAS_SCIPY = True
except ImportError:  # pragma: no cover - pure-Python fallback
    _HAS_SCIPY = False

from ..game.catalog import FINISH_BALLOON_ALLOWED_BALLS
from ..runtime.control import State
from .ballistics import BALL_FLIGHT_PARAMS, max_horizontal_reach, required_launch_speed
from .guide import (
    AIR_THRUST_SCALE,
    BALL_FLIGHT_MARGIN,
    BALL_UP,
    BALLS,
    BY_PART,
    FLIGHT_TIME_CELLS,
    MAX_LAUNCH_SLOPE,
    NOWHERE,
    SAG,
    TOP_SPEED,
    TRAFO_REACH,
    Guide,
    Point3,
    Ways,
    part_kind,
)
from .search import Node, nearest

INF_BREAKS = 1 << 20
_UNREACHABLE: tuple[int, float] = (INF_BREAKS, math.inf)
_BALL_PREFIX = {'Wood': 'W', 'Stone': 'S', 'Paper': 'P'}
_NEEDED_COST_GAP = 250.0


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
    min_sector: int = 1,
) -> SectorBallPlan:
    """Compute whole-level backward DP over ball kinds from the final goal back to `min_sector`.

    Sectors where at least one `(entry, exit)` reaches with 0 synthetic `unknown` breaks
    avoid `_join()` overhead for reachable pairs. Disconnected pairs optionally check
    1-break connectivity so hard ball soft-locks are separated from reachable routes.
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

    stop_sector = max(1, min(n_sectors, min_sector))
    if stop_sector >= n_sectors:
        return SectorBallPlan(transitions, tail_value, allowed_exit_balls)

    switch_balls = frozenset(ways.switch.values())
    for sector in range(n_sectors, stop_sector, -1):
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
        downstream = tail_value[sector + 1]
        active_exits = [b for b in BALLS if downstream[b][0] < INF_BREAKS]
        sec_trans = ways.sector_transitions(
            start_at,
            goal_at,
            active_exits,
            switch_balls=switch_balls,
            downstream_breaks={b: downstream[b][0] for b in BALLS},
            use_join=use_join,
            inf_breaks=INF_BREAKS,
        )
        sec_tail: dict[str, tuple[int, float]] = {b: _UNREACHABLE for b in BALLS}
        for exit_ball in active_exits:
            d_val = downstream[exit_ball]
            for entry_ball in BALLS:
                val = sec_trans[(entry_ball, exit_ball)]
                if val[0] < INF_BREAKS:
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


# ---------------------------------------------------------------------------
# Rolling strongly connected components (shared by M3 shortcuts & M4 analysis)
# ---------------------------------------------------------------------------


@dataclass(frozen=True, slots=True)
class RegionInfo:
    """One directed rolling strongly connected component for a single ball material."""

    region_id: str
    ball: str
    size: int
    representative: Point3
    trafos: tuple[str, ...] = ()
    has_rim: bool = False

    def to_dict(self) -> dict[str, object]:
        return {
            'id': self.region_id,
            'ball': self.ball,
            'size': self.size,
            'representative': [round(c, 2) for c in self.representative],
            'trafos': list(self.trafos),
            'has_rim': self.has_rim,
        }


@dataclass(frozen=True, slots=True)
class RollingRegions:
    """Ball-partitioned rolling SCC decomposition of a `Ways` graph."""

    node_region: dict[str, dict[Node, str]]
    regions: dict[str, dict[str, RegionInfo]]
    members: dict[str, dict[str, tuple[Node, ...]]]
    rolling_in: dict[str, dict[str, frozenset[str]]]

    def region_at(self, at: Point3, ball: str, ways: Ways, *, reach: int = 3) -> str | None:
        node = nearest(ways.ground, (at[0], at[1] - BALL_UP, at[2]), reach)
        if node is None:
            return None
        return self.node_region.get(ball, {}).get(node)


def _tarjan_scc(n: int, src: np.ndarray, dst: np.ndarray) -> np.ndarray:
    """Iterative Tarjan SCC fallback when SciPy is unavailable."""
    adj: list[list[int]] = [[] for _ in range(n)]
    for u, v in zip(src.tolist(), dst.tolist()):
        adj[u].append(v)
    index = 0
    indices = [-1] * n
    lowlink = [0] * n
    on_stack = bytearray(n)
    tarjan_stack: list[int] = []
    labels = np.empty(n, dtype=np.int32)
    comp_id = 0
    for start in range(n):
        if indices[start] >= 0:
            continue
        call_stack: list[tuple[int, int]] = [(start, 0)]
        indices[start] = lowlink[start] = index
        index += 1
        tarjan_stack.append(start)
        on_stack[start] = 1
        while call_stack:
            v, ei = call_stack[-1]
            nbrs = adj[v]
            if ei < len(nbrs):
                call_stack[-1] = (v, ei + 1)
                w = nbrs[ei]
                if indices[w] < 0:
                    indices[w] = lowlink[w] = index
                    index += 1
                    tarjan_stack.append(w)
                    on_stack[w] = 1
                    call_stack.append((w, 0))
                elif on_stack[w] and indices[w] < lowlink[v]:
                    lowlink[v] = indices[w]
            else:
                call_stack.pop()
                if call_stack:
                    pv = call_stack[-1][0]
                    if lowlink[v] < lowlink[pv]:
                        lowlink[pv] = lowlink[v]
                if lowlink[v] == indices[v]:
                    while True:
                        w = tarjan_stack.pop()
                        on_stack[w] = 0
                        labels[w] = comp_id
                        if w == v:
                            break
                    comp_id += 1
    return labels


def rolling_regions(ways: Ways) -> RollingRegions:
    """Compute directed rolling strongly connected components per ball (cut at foreign trafos)."""
    rg = ways.rolling_graph_arrays()
    nodes = rg.nodes
    places = rg.places
    switch_ball = rg.switch_ball
    n_nodes = len(nodes)
    dead = ways.dead
    rim = ways.rim
    trafo_items = list(ways.trafo_names.items())

    # Precompute trafo names touching each node ID (only for nodes with switch_ball set).
    node_trafos: dict[int, tuple[str, ...]] = {}
    if trafo_items:
        for nid, sw in enumerate(switch_ball):
            if sw is None:
                continue
            px, py, pz = places[nid]
            hit = sorted(
                tname for tname, tat in trafo_items
                if math.dist((px, py + BALL_UP, pz), tat) < TRAFO_REACH
            )
            if hit:
                node_trafos[nid] = tuple(hit)

    node_region_all: dict[str, dict[Node, str]] = {}
    regions_all: dict[str, dict[str, RegionInfo]] = {}
    members_all: dict[str, dict[str, tuple[Node, ...]]] = {}
    rolling_in_all: dict[str, dict[str, frozenset[str]]] = {}

    for ball in BALLS:
        prefix = _BALL_PREFIX[ball]
        src, dst = rg.edges_by_ball[ball]
        if n_nodes == 0:
            node_region_all[ball] = {}
            regions_all[ball] = {}
            members_all[ball] = {}
            rolling_in_all[ball] = {}
            continue
        if _HAS_SCIPY:
            mat = _csr_matrix(
                (np.ones(len(src), dtype=np.int8), (src, dst)),
                shape=(n_nodes, n_nodes),
            )
            _, labels = _csgraph_scc(mat, directed=True, connection='strong', return_labels=True)
        else:
            labels = _tarjan_scc(n_nodes, src, dst)

        by_raw: dict[int, list[int]] = defaultdict(list)
        for nid, raw_cid in enumerate(labels.tolist()):
            nd = nodes[nid]
            if nd in dead:
                continue
            sw = switch_ball[nid]
            if sw is not None and sw != ball:
                continue
            by_raw[raw_cid].append(nid)

        ordered = sorted(by_raw.values(), key=lambda ids: (-len(ids), nodes[ids[0]]))
        nr_map: dict[Node, str] = {}
        reg_map: dict[str, RegionInfo] = {}
        mem_map: dict[str, tuple[Node, ...]] = {}
        nid_to_rid: list[str | None] = [None] * n_nodes
        for idx_c, ids in enumerate(ordered):
            rid = f'{prefix}{idx_c}'
            size = len(ids)
            cx = sum(places[i][0] for i in ids) / size
            cy = sum(places[i][1] for i in ids) / size
            cz = sum(places[i][2] for i in ids) / size
            rep_id = min(
                ids,
                key=lambda i: (places[i][0] - cx) ** 2 + (places[i][1] - cy) ** 2 + (places[i][2] - cz) ** 2,
            )
            tset: set[str] = set()
            has_rim = False
            mem_nodes: list[Node] = []
            for i in ids:
                nd = nodes[i]
                nr_map[nd] = rid
                nid_to_rid[i] = rid
                mem_nodes.append(nd)
                if not has_rim and nd in rim:
                    has_rim = True
                nt = node_trafos.get(i)
                if nt:
                    tset.update(nt)
            reg_map[rid] = RegionInfo(
                region_id=rid,
                ball=ball,
                size=size,
                representative=places[rep_id],
                trafos=tuple(sorted(tset)),
                has_rim=has_rim,
            )
            mem_map[rid] = tuple(mem_nodes)

        in_map: dict[str, set[str]] = defaultdict(set)
        for u_id, v_id in zip(src.tolist(), dst.tolist()):
            ru = nid_to_rid[u_id]
            rv = nid_to_rid[v_id]
            if ru is not None and rv is not None and ru != rv:
                in_map[rv].add(ru)
        node_region_all[ball] = nr_map
        regions_all[ball] = reg_map
        members_all[ball] = mem_map
        rolling_in_all[ball] = {rid: frozenset(srcs) for rid, srcs in in_map.items()}

    return RollingRegions(node_region_all, regions_all, members_all, rolling_in_all)


# ---------------------------------------------------------------------------
# M3: Static shortcut proposals (island, high_drop, seesaw_ramp, base_step)
# ---------------------------------------------------------------------------


@dataclass(frozen=True, slots=True)
class ShortcutProposal:
    """A ranked candidate shortcut anchored to an incumbent sector route."""

    kind: str  # 'island' | 'high_drop' | 'seesaw_ramp' | 'base_step'
    launch_at: Point3
    land_at: Point3
    target_nodes: tuple[Node, ...]
    ball: str
    route_step_index: int
    est_saved_cost: float
    metadata: dict[str, object] = field(default_factory=dict)

    def to_dict(self) -> dict[str, object]:
        return {
            'kind': self.kind,
            'ball': self.ball,
            'launch_at': [round(c, 2) for c in self.launch_at],
            'land_at': [round(c, 2) for c in self.land_at],
            'route_step_index': self.route_step_index,
            'est_saved_cost': round(self.est_saved_cost, 1),
            'target_count': len(self.target_nodes),
            'metadata': dict(self.metadata),
        }


def _nearest_anchor_indices(
    query_pts: np.ndarray,
    anchor_pts: np.ndarray,
    radius_xz: float,
    max_dy: float,
) -> tuple[np.ndarray, np.ndarray]:
    """Return `(q_idx, a_idx)` picking closest baseline anchor in XZ within `radius_xz` and `max_dy`."""
    if len(query_pts) == 0 or len(anchor_pts) == 0:
        empty = np.empty(0, dtype=np.int32)
        return empty, empty
    if _HAS_SCIPY:
        tree = _cKDTree(anchor_pts[:, (0, 2)])
        lists = tree.query_ball_point(query_pts[:, (0, 2)], radius_xz)
        q_out: list[int] = []
        a_out: list[int] = []
        for qi, cands in enumerate(lists):
            if not cands:
                continue
            qy = float(query_pts[qi, 1])
            qx = float(query_pts[qi, 0])
            qz = float(query_pts[qi, 2])
            best_a = -1
            best_d = math.inf
            for ai in cands:
                if abs(float(anchor_pts[ai, 1]) - qy) > max_dy:
                    continue
                d = (float(anchor_pts[ai, 0]) - qx) ** 2 + (float(anchor_pts[ai, 2]) - qz) ** 2
                if d < best_d:
                    best_d = d
                    best_a = ai
            if best_a >= 0:
                q_out.append(qi)
                a_out.append(best_a)
        return np.asarray(q_out, dtype=np.int32), np.asarray(a_out, dtype=np.int32)
    dx = query_pts[:, None, 0] - anchor_pts[None, :, 0]
    dz = query_pts[:, None, 2] - anchor_pts[None, :, 2]
    dy = np.abs(query_pts[:, None, 1] - anchor_pts[None, :, 1])
    d2 = dx * dx + dz * dz
    ok = (d2 <= radius_xz * radius_xz) & (dy <= max_dy)
    has = ok.any(axis=1)
    q_idx = np.nonzero(has)[0].astype(np.int32)
    if len(q_idx) == 0:
        return q_idx, q_idx
    masked = np.where(ok[q_idx], d2[q_idx], np.inf)
    a_idx = masked.argmin(axis=1).astype(np.int32)
    return q_idx, a_idx


def _target_patch(ways: Ways, center: Node, members: tuple[Node, ...] | None = None, limit: int = 16) -> tuple[Node, ...]:
    cx, cy, cz = ways.place(center)
    pool = members if members else (center,)
    if len(pool) <= limit:
        return tuple(sorted(pool))
    ranked = sorted(
        pool,
        key=lambda n: (
            (ways.place(n)[0] - cx) ** 2
            + (ways.place(n)[1] - cy) ** 2
            + (ways.place(n)[2] - cz) ** 2,
            n,
        ),
    )
    return tuple(ranked[:limit])


def propose_shortcuts(
    ways: Ways,
    guide: Guide,
    route_points: Sequence[tuple[Point3, str]],
    *,
    limit: int = 4,
    min_saved_cost: float = 25.0,
    launch_radius: float = 6.0,
    regions: RollingRegions | None = None,
) -> list[ShortcutProposal]:
    """Rank up to `limit` static shortcut proposals anchored along `route_points`.

    Families:
    - `high_drop`: deep / multi-band or long-range flight cuts skipping downstream road.
    - `island`: isolated rolling SCCs (`size >= 4`) lacking rolling entry from mainline.
    - `seesaw_ramp`: upward-pitched `P_Modul_30_Wippe` deck launches over downstream drops.
    - `base_step`: two-hop `A -> small protruding ledge -> B` stepping-stone cuts.
    """
    if limit <= 0 or not route_points:
        return []
    if guide.flight_doubt == 0.0 and not guide.extra and not guide.places:
        eval_guide = guide
    else:
        eval_guide = Guide(ways, guide.goal, flight_doubt=0.0, goal_balls=guide.goal_balls)
    if eval_guide.remaining(route_points[0][0], route_points[0][1]) >= NOWHERE:
        eval_guide.start_from(route_points[0][0], route_points[0][1])

    # Baseline remaining estimate per anchor:
    # - For multi-point incumbent trajectories (`n_pts > 1`), use pure geometric remaining curve
    #   length `tail_dist` so static `BLOCKED_LAUNCH_COST` / `flight_doubt` penalties never inflate
    #   `est_saved_cost` into bogus +4000 scores near the end of a sector.
    # - When a candidate landing falls near the incumbent route (`<= 10u`, `|dy| <= 4u`), evaluate
    #   its remaining distance directly from `tail_dist[j]` so a tiny hop `A -> B` never gets
    #   credited with a deeper drop occurring downstream of `B`.
    n_pts = len(route_points)
    last_pt, last_ball = route_points[-1]
    tail_end = math.dist(last_pt, guide.goal) if n_pts > 1 else eval_guide.remaining(last_pt, last_ball)
    if tail_end >= NOWHERE:
        tail_end = math.dist(last_pt, guide.goal)
    tail_dist = [0.0] * n_pts
    tail_dist[-1] = tail_end
    for i in range(n_pts - 2, -1, -1):
        tail_dist[i] = tail_dist[i + 1] + math.dist(route_points[i][0], route_points[i + 1][0])

    anchor_rem: list[float] = []
    for i, (pt, ball) in enumerate(route_points):
        if n_pts > 1:
            anchor_rem.append(tail_dist[i])
        else:
            g_rem = guide.remaining(pt, ball)
            anchor_rem.append(g_rem if g_rem < NOWHERE else tail_dist[i])

    regs = regions if regions is not None else rolling_regions(ways)
    anchor_floor = np.array(
        [(pt[0], pt[1] - BALL_UP, pt[2]) for pt, _ in route_points], dtype=np.float64,
    )
    anchor_tree = _cKDTree(anchor_floor[:, (0, 2)]) if (_HAS_SCIPY and n_pts > 1) else None
    anchor_balls = [b for _, b in route_points]
    active_balls = tuple(dict.fromkeys(b for b in anchor_balls if b in BALL_FLIGHT_PARAMS))
    if not active_balls:
        return []

    main_regions: dict[str, set[str]] = {b: set() for b in BALLS}
    for (pt, ball) in route_points:
        rid = regs.region_at(pt, ball, ways)
        if rid is not None:
            main_regions[ball].add(rid)

    def _same_early_deck(v_pt: Point3, a_idx: int) -> bool:
        """Reject tiny horizontal hops landing right beside a nearby anchor of the incumbent path."""
        base_r = anchor_rem[a_idx]
        vx, vy, vz = v_pt
        for j in range(max(0, a_idx - 2), min(n_pts, a_idx + 4)):
            if abs(float(anchor_floor[j, 1]) - vy) <= 3.5:
                if math.hypot(float(anchor_floor[j, 0]) - vx, float(anchor_floor[j, 2]) - vz) <= 8.0:
                    if base_r - anchor_rem[j] < min_saved_cost:
                        return True
        return False

    def _route_land_rem(v_pt: Point3, a_idx: int) -> float | None:
        """If `v_pt` rejoins the incumbent trajectory within 10u XZ & 4u Y, return its `tail_dist`."""
        if n_pts <= 1:
            return None
        vx, vy, vz = v_pt
        if anchor_tree is not None:
            hits = anchor_tree.query_ball_point((vx, vz), 10.0)
        else:
            hits = np.nonzero(
                np.hypot(anchor_floor[:, 0] - vx, anchor_floor[:, 2] - vz) <= 10.0
            )[0].tolist()
        best_j = -1
        best_d = math.inf
        for j in hits:
            if abs(float(anchor_floor[j, 1]) - vy) > 4.0:
                continue
            d = math.hypot(float(anchor_floor[j, 0]) - vx, float(anchor_floor[j, 2]) - vz)
            # If the route loops back over itself, prefer the latest downstream pass.
            if j > a_idx and (best_j <= a_idx or tail_dist[j] + d < tail_dist[best_j] + best_d):
                best_j = j
                best_d = d
            elif best_j < 0 or (best_j <= a_idx and d < best_d):
                best_j = j
                best_d = d
        if best_j < 0:
            return None
        return tail_dist[best_j] + best_d

    def _eval_rem(node: Node, ball: str, a_idx: int = -1) -> float:
        rem = eval_guide.cost.get((node, ball), math.inf)
        if not (math.isfinite(rem) and rem < NOWHERE):
            return math.inf
        if a_idx >= 0 and n_pts > 1:
            r_rem = _route_land_rem(ways.place(node), a_idx)
            if r_rem is not None:
                return r_rem
        return rem

    candidates: list[ShortcutProposal] = []
    seen_island_regs: set[tuple[str, str]] = set()

    # Pre-index per-ball anchors for fast proximity queries.
    ball_anchor_idx: dict[str, np.ndarray] = {}
    for ball in active_balls:
        idxs = [i for i, b in enumerate(anchor_balls) if b == ball]
        ball_anchor_idx[ball] = np.asarray(idxs, dtype=np.int32)

    # 1) Flight-backed `high_drop` and `island` proposals.
    if ways.flights:
        uniq_launches = sorted({u for u, _ in ways.flights if u not in ways.dead})
        if uniq_launches:
            u_pts = np.array([ways.place(u) for u in uniq_launches], dtype=np.float64)
            by_launch: dict[Node, list[Node]] = defaultdict(list)
            seen_uv: set[tuple[Node, Node]] = set()
            for u, v in ways.flights:
                if (u, v) not in seen_uv and u not in ways.dead and v not in ways.dead:
                    seen_uv.add((u, v))
                    by_launch[u].append(v)
            fc_ball = ways.flight_conditions_ball
            fc_gen = ways.flight_conditions
            for ball in active_balls:
                a_map = ball_anchor_idx[ball]
                qi_arr, ai_loc = _nearest_anchor_indices(
                    u_pts, anchor_floor[a_map], launch_radius, 3.5,
                )
                max_spd = TOP_SPEED[ball] + BALL_FLIGHT_MARGIN.get(ball, 0.25)
                nr_map = regs.node_region[ball]
                reg_map = regs.regions[ball]
                rin_map = regs.rolling_in[ball]
                mem_map = regs.members[ball]
                main_b = main_regions[ball]
                for qi, al in zip(qi_arr.tolist(), ai_loc.tolist()):
                    u = uniq_launches[qi]
                    a_idx = int(a_map[al])
                    ux, uy, uz = ways.place(u)
                    base_r = anchor_rem[a_idx]
                    u_reg = nr_map.get(u)
                    for v in by_launch[u]:
                        v_ball = ways.switch.get(v, ball)
                        rem_v = _eval_rem(v, v_ball, a_idx)
                        if not math.isfinite(rem_v):
                            continue
                        vx, vy, vz = ways.place(v)
                        fall = uy - vy
                        reach = math.hypot(vx - ux, vz - uz)
                        cond = fc_ball.get((u, v, ball)) or fc_gen.get((u, v))
                        spd = cond.speed if cond is not None else 0.0
                        air_f = cond.air_frames if cond is not None else 0.0
                        if spd > max_spd:
                            continue
                        jump_cost = max(reach, FLIGHT_TIME_CELLS * air_f)
                        saved = base_r - (rem_v + jump_cost)
                        if saved < min_saved_cost:
                            continue
                        v_reg = nr_map.get(v) if v_ball == ball else regs.node_region[v_ball].get(v)
                        is_island = (
                            v_ball == ball
                            and v_reg is not None
                            and v_reg not in main_b
                            and reg_map[v_reg].size >= 4
                            and not (rin_map.get(v_reg, frozenset()) & main_b)
                        )
                        if not is_island:
                            if fall < 6.0 and reach <= 12.0:
                                continue
                            if v_reg == u_reg and fall < 6.0 and reach < 14.0:
                                continue
                            if _same_early_deck((vx, vy, vz), a_idx):
                                continue
                        else:
                            seen_island_regs.add((ball, v_reg))
                        p_kind = 'island' if is_island else 'high_drop'
                        patch = _target_patch(
                            ways, v,
                            mem_map.get(v_reg) if (is_island and v_reg is not None) else None,
                        )
                        candidates.append(ShortcutProposal(
                            kind=p_kind,
                            launch_at=(ux, uy, uz),
                            land_at=(vx, vy, vz),
                            target_nodes=patch,
                            ball=ball,
                            route_step_index=a_idx,
                            est_saved_cost=saved,
                            metadata={
                                'fall': round(fall, 2),
                                'reach': round(reach, 2),
                                'speed': round(spd, 3),
                                'air_frames': round(air_f, 1),
                                'target_region': v_reg,
                                'land_ball': v_ball,
                            },
                        ))

    # 2) Direct ballistic `island` scan for isolated SCCs (`size >= 4`) not yet hit by static flights.
    rim_list = sorted(r for r in ways.rim if r not in ways.dead)
    if rim_list:
        rim_pts = np.array([ways.place(r) for r in rim_list], dtype=np.float64)
        for ball in active_balls:
            a_map = ball_anchor_idx[ball]
            rq, ra = _nearest_anchor_indices(rim_pts, anchor_floor[a_map], launch_radius, 3.5)
            if len(rq) == 0:
                continue
            bp = BALL_FLIGHT_PARAMS[ball]
            v_cap = TOP_SPEED[ball] + BALL_FLIGHT_MARGIN.get(ball, 0.20)
            main_b = main_regions[ball]
            rin_map = regs.rolling_in[ball]
            reg_map = regs.regions[ball]
            mem_map = regs.members[ball]
            # Collect best landing node per candidate isolated SCC.
            isl_nodes: list[Node] = []
            isl_rids: list[str] = []
            isl_rems: list[float] = []
            for rid, rinfo in reg_map.items():
                if rinfo.size < 4 or rid in main_b or (ball, rid) in seen_island_regs:
                    continue
                if rin_map.get(rid, frozenset()) & main_b:
                    continue
                best_n: Node | None = None
                best_rm = math.inf
                for nd in mem_map[rid]:
                    rm = _eval_rem(nd, ball)
                    if rm < best_rm:
                        best_rm = rm
                        best_n = nd
                if best_n is not None and math.isfinite(best_rm):
                    isl_nodes.append(best_n)
                    isl_rids.append(rid)
                    isl_rems.append(best_rm)
            if not isl_nodes:
                continue
            src_pts = rim_pts[rq]
            dst_pts = np.array([ways.place(n) for n in isl_nodes], dtype=np.float64)
            dx = dst_pts[None, :, 0] - src_pts[:, None, 0]
            dz = dst_pts[None, :, 2] - src_pts[:, None, 2]
            dy = src_pts[:, None, 1] - dst_pts[None, :, 1]
            dist_xz = np.hypot(dx, dz)
            cand_mask = (dist_xz >= 2.0) & (dist_xz <= 60.0) & (dy >= -0.5)
            si_arr, di_arr = np.nonzero(cand_mask)
            if len(si_arr):
                vr_arr, ta_arr = required_launch_speed(
                    dist_xz[si_arr, di_arr], dy[si_arr, di_arr], 0.0,
                    dx[si_arr, di_arr], dz[si_arr, di_arr], bp,
                    sag=SAG, thrust_scale=AIR_THRUST_SCALE,
                )
                ok_i = np.nonzero(np.isfinite(ta_arr) & (vr_arr <= v_cap))[0]
                for k_i in ok_i.tolist():
                    si = int(si_arr[k_i])
                    di = int(di_arr[k_i])
                    a_idx = int(a_map[int(ra[si])])
                    reach = float(dist_xz[si, di])
                    air_f = float(ta_arr[k_i])
                    saved = anchor_rem[a_idx] - (isl_rems[di] + max(reach, FLIGHT_TIME_CELLS * air_f))
                    if saved < min_saved_cost:
                        continue
                    rid = isl_rids[di]
                    v_node = isl_nodes[di]
                    candidates.append(ShortcutProposal(
                        kind='island',
                        launch_at=tuple(float(c) for c in src_pts[si]),  # type: ignore[arg-type]
                        land_at=tuple(float(c) for c in dst_pts[di]),  # type: ignore[arg-type]
                        target_nodes=_target_patch(ways, v_node, mem_map[rid]),
                        ball=ball,
                        route_step_index=a_idx,
                        est_saved_cost=saved,
                        metadata={
                            'fall': round(float(dy[si, di]), 2),
                            'reach': round(reach, 2),
                            'speed': round(float(vr_arr[k_i]), 3),
                            'air_frames': round(air_f, 1),
                            'target_region': rid,
                            'region_size': reg_map[rid].size,
                        },
                    ))

    # 3) Tilted seesaw ramp launches (`P_Modul_30_Wippe`).
    decks = ways.seesaw_decks()
    if decks:
        layers = ways.ground.layers
        all_nodes = [
            (i, j, k)
            for (i, j), hs in layers.items()
            for k in range(len(hs))
            if (i, j, k) not in ways.dead
        ]
        all_pts = np.array([ways.place(n) for n in all_nodes], dtype=np.float64) if all_nodes else np.empty((0, 3))
        land_tree = _cKDTree(all_pts[:, (0, 2)]) if (_HAS_SCIPY and len(all_nodes)) else None
        for pname, high_nodes, (ax, az), grad in decks:
            lip_slope = min(MAX_LAUNCH_SLOPE, grad)
            h_pts = np.array([ways.place(n) for n in high_nodes], dtype=np.float64)
            for ball in active_balls:
                a_map = ball_anchor_idx[ball]
                hq, ha = _nearest_anchor_indices(h_pts, anchor_floor[a_map], launch_radius + 6.0, 5.0)
                if len(hq) == 0 or len(all_nodes) == 0:
                    continue
                # Pick the furthest outward high-end node along (ax, az) near the incumbent route.
                best_pair = max(
                    range(len(hq)),
                    key=lambda idx_h: float(h_pts[int(hq[idx_h]), 0]) * ax + float(h_pts[int(hq[idx_h]), 2]) * az,
                )
                hi_pick = int(hq[best_pair])
                a_idx = int(a_map[int(ha[best_pair])])
                ux, uy, uz = (float(h_pts[hi_pick, 0]), float(h_pts[hi_pick, 1]), float(h_pts[hi_pick, 2]))
                bp = BALL_FLIGHT_PARAMS[ball]
                v0_top = TOP_SPEED[ball]
                max_drop = max(2.0, uy - float(all_pts[:, 1].min()))
                rmax = min(
                    80.0,
                    max_horizontal_reach(
                        max_drop, v0_top, bp,
                        vy0=v0_top * lip_slope, sag=SAG, thrust_scale=AIR_THRUST_SCALE,
                    ),
                )
                if rmax < 3.0:
                    continue
                if land_tree is not None:
                    cand_ids = np.asarray(land_tree.query_ball_point((ux, uz), rmax), dtype=np.int32)
                else:
                    cand_ids = np.nonzero(np.hypot(all_pts[:, 0] - ux, all_pts[:, 2] - uz) <= rmax)[0].astype(np.int32)
                if len(cand_ids) == 0:
                    continue
                dx = all_pts[cand_ids, 0] - ux
                dz = all_pts[cand_ids, 2] - uz
                dist_xz = np.hypot(dx, dz)
                fall = uy - all_pts[cand_ids, 1]
                fwd = np.where(dist_xz > 1e-6, (dx * ax + dz * az) / np.maximum(dist_xz, 1e-6), 0.0)
                keep = (dist_xz >= 3.0) & (fall >= -1.0) & (fwd >= 0.70)
                if not np.any(keep):
                    continue
                k_ids = cand_ids[keep]
                vr_s, ta_s = required_launch_speed(
                    dist_xz[keep], fall[keep], lip_slope, dx[keep], dz[keep], bp,
                    sag=SAG, thrust_scale=AIR_THRUST_SCALE,
                )
                v_cap = v0_top + BALL_FLIGHT_MARGIN.get(ball, 0.25)
                ok_s = np.nonzero(np.isfinite(ta_s) & (vr_s <= v_cap))[0]
                best_prop: ShortcutProposal | None = None
                for oi in ok_s.tolist():
                    v_node = all_nodes[int(k_ids[oi])]
                    if ways.on_top.get(v_node) == pname:
                        continue
                    v_ball = ways.switch.get(v_node, ball)
                    rem_v = _eval_rem(v_node, v_ball, a_idx)
                    if not math.isfinite(rem_v):
                        continue
                    reach = float(dist_xz[keep][oi])
                    air_f = float(ta_s[oi])
                    saved = anchor_rem[a_idx] - (rem_v + max(reach, FLIGHT_TIME_CELLS * air_f))
                    if saved < min_saved_cost:
                        continue
                    if best_prop is None or saved > best_prop.est_saved_cost:
                        v_part = ways.on_top.get(v_node)
                        best_prop = ShortcutProposal(
                            kind='seesaw_ramp',
                            launch_at=(ux, uy, uz),
                            land_at=ways.place(v_node),
                            target_nodes=_target_patch(ways, v_node),
                            ball=ball,
                            route_step_index=a_idx,
                            est_saved_cost=saved,
                            metadata={
                                'part': pname,
                                'lip_slope': round(lip_slope, 3),
                                'fall': round(float(fall[keep][oi]), 2),
                                'reach': round(reach, 2),
                                'speed': round(float(vr_s[oi]), 3),
                                'air_frames': round(air_f, 1),
                                'land_part': part_kind(v_part) if v_part else None,
                            },
                        )
                if best_prop is not None:
                    candidates.append(best_prop)

    # 4) Small protruding mechanism / ledge stepping stones (`base_step`: A -> ledge -> B).
    if rim_list:
        rim_pts_bs = np.array([ways.place(r) for r in rim_list], dtype=np.float64)
        for ball in active_balls:
            reg_map = regs.regions[ball]
            mem_map = regs.members[ball]
            main_b = main_regions[ball]
            # Pick small non-mainline ledges (1..24 cells) that sit near loose parts or on/near a module.
            step_nodes: list[Node] = []
            step_rids: list[str] = []
            loose_pts = [at for _, at in ways.loose]
            for rid, rinfo in reg_map.items():
                if rid in main_b or not (1 <= rinfo.size <= 24):
                    continue
                rx, ry, rz = rinfo.representative
                near_mech = any(
                    ways.in_way.get(nd) or ways.on_top.get(nd) for nd in mem_map[rid]
                ) or any(math.dist((rx, ry, rz), lp) <= BY_PART for lp in loose_pts)
                if not near_mech:
                    continue
                step_nodes.append(mem_map[rid][0])
                step_rids.append(rid)
            if not step_nodes:
                continue
            a_map = ball_anchor_idx[ball]
            rq, ra = _nearest_anchor_indices(rim_pts_bs, anchor_floor[a_map], launch_radius, 3.5)
            if len(rq) == 0:
                continue
            st_pts = np.array([ways.place(n) for n in step_nodes], dtype=np.float64)
            src_pts = rim_pts_bs[rq]
            bp = BALL_FLIGHT_PARAMS[ball]
            v_cap = TOP_SPEED[ball] + BALL_FLIGHT_MARGIN.get(ball, 0.20)
            # Hop 1: src -> step (2.5..14u)
            dx1 = st_pts[None, :, 0] - src_pts[:, None, 0]
            dz1 = st_pts[None, :, 2] - src_pts[:, None, 2]
            dy1 = src_pts[:, None, 1] - st_pts[None, :, 1]
            d1 = np.hypot(dx1, dz1)
            h1_s, h1_t = np.nonzero((d1 >= 2.0) & (d1 <= 14.0) & (dy1 >= -0.5))
            if len(h1_s) == 0:
                continue
            v1, t1 = required_launch_speed(
                d1[h1_s, h1_t], dy1[h1_s, h1_t], 0.0, dx1[h1_s, h1_t], dz1[h1_s, h1_t], bp,
                sag=SAG, thrust_scale=AIR_THRUST_SCALE,
            )
            ok1 = np.nonzero(np.isfinite(t1) & (v1 <= v_cap))[0]
            if len(ok1) == 0:
                continue
            best_hop1: dict[int, tuple[int, int, float]] = {}
            for oi in ok1.tolist():
                si = int(h1_s[oi])
                ti = int(h1_t[oi])
                dist_val = float(d1[si, ti])
                prev = best_hop1.get(ti)
                if prev is None or dist_val < prev[2]:
                    best_hop1[ti] = (si, int(a_map[int(ra[si])]), dist_val)
            # Hop 2: step -> lower/downstream rim node (2.0..18u)
            rim_tree = _cKDTree(rim_pts_bs[:, (0, 2)]) if _HAS_SCIPY else None
            nr_map = regs.node_region[ball]
            for ti, (si, a_idx, dist1) in best_hop1.items():
                sx, sy, sz = (float(st_pts[ti, 0]), float(st_pts[ti, 1]), float(st_pts[ti, 2]))
                s_rid = step_rids[ti]
                if rim_tree is not None:
                    nbs = rim_tree.query_ball_point((sx, sz), 18.0)
                else:
                    nbs = np.nonzero(np.hypot(rim_pts_bs[:, 0] - sx, rim_pts_bs[:, 2] - sz) <= 18.0)[0].tolist()
                if not nbs:
                    continue
                nb_arr = np.asarray(nbs, dtype=np.int32)
                dx2 = rim_pts_bs[nb_arr, 0] - sx
                dz2 = rim_pts_bs[nb_arr, 2] - sz
                dy2 = sy - rim_pts_bs[nb_arr, 1]
                d2 = np.hypot(dx2, dz2)
                m2 = (d2 >= 2.0) & (d2 <= 18.0) & (dy2 >= -0.5)
                if not np.any(m2):
                    continue
                nb_k = nb_arr[m2]
                v2, t2 = required_launch_speed(
                    d2[m2], dy2[m2], 0.0, dx2[m2], dz2[m2], bp,
                    sag=SAG, thrust_scale=AIR_THRUST_SCALE,
                )
                ok2 = np.nonzero(np.isfinite(t2) & (v2 <= v_cap))[0]
                best_bs: ShortcutProposal | None = None
                for oj in ok2.tolist():
                    v_node = rim_list[int(nb_k[oj])]
                    if nr_map.get(v_node) == s_rid:
                        continue
                    rem_v = _eval_rem(v_node, ways.switch.get(v_node, ball), a_idx)
                    if not math.isfinite(rem_v):
                        continue
                    dist2 = float(d2[m2][oj])
                    saved = anchor_rem[a_idx] - (rem_v + dist1 + dist2)
                    if saved < min_saved_cost:
                        continue
                    if best_bs is None or saved > best_bs.est_saved_cost:
                        best_bs = ShortcutProposal(
                            kind='base_step',
                            launch_at=tuple(float(c) for c in src_pts[si]),  # type: ignore[arg-type]
                            land_at=(sx, sy, sz),
                            target_nodes=_target_patch(ways, step_nodes[ti], mem_map[s_rid]),
                            ball=ball,
                            route_step_index=a_idx,
                            est_saved_cost=saved,
                            metadata={
                                'step_region': s_rid,
                                'hop1_dist': round(dist1, 2),
                                'hop2_dist': round(dist2, 2),
                                'next_land_at': [round(c, 2) for c in ways.place(v_node)],
                            },
                        )
                if best_bs is not None:
                    candidates.append(best_bs)

    if not candidates:
        return []
    # Deduplicate by coarse (kind, ball, land bucket); prefer specific tags over generic high_drop
    # when two proposals cover essentially the same (launch, land) jump.
    by_bucket: dict[tuple[str, str, int, int, int], ShortcutProposal] = {}
    for prop in candidates:
        lx, ly, lz = prop.land_at
        bkey = (prop.kind, prop.ball, math.floor(lx / 10.0), math.floor(ly / 8.0), math.floor(lz / 10.0))
        prev = by_bucket.get(bkey)
        if prev is None or prop.est_saved_cost > prev.est_saved_cost:
            by_bucket[bkey] = prop
    kind_prio = {'seesaw_ramp': 0, 'island': 1, 'base_step': 2, 'high_drop': 3}
    ranked = sorted(
        by_bucket.values(),
        key=lambda p: (-round(p.est_saved_cost, 1), kind_prio.get(p.kind, 9), p.launch_at, p.land_at),
    )
    selected: list[ShortcutProposal] = []
    for prop in ranked:
        dup_idx = next(
            (
                i for i, kept in enumerate(selected)
                if prop.ball == kept.ball
                and math.dist(prop.launch_at, kept.launch_at) < 8.0
                and math.dist(prop.land_at, kept.land_at) < 8.0
            ),
            None,
        )
        if dup_idx is not None:
            kept = selected[dup_idx]
            if (
                kept.kind == 'high_drop'
                and prop.kind != 'high_drop'
                and prop.est_saved_cost >= kept.est_saved_cost - 15.0
            ):
                selected[dup_idx] = prop
            continue
        selected.append(prop)
        if len(selected) >= limit:
            break
    selected.sort(key=lambda p: (-p.est_saved_cost, kind_prio.get(p.kind, 9), p.launch_at, p.land_at))
    return selected[:limit]


# ---------------------------------------------------------------------------
# M4: Static sector diagnostics & counterfactual mechanism impact
# ---------------------------------------------------------------------------


@dataclass(frozen=True, slots=True)
class RegionLink:
    """Representative static inter-region transition."""

    src_region: str
    dst_region: str
    ball: str
    dst_ball: str
    kind: str
    cost: float
    src_at: Point3
    dst_at: Point3
    part: str | None = None

    def to_dict(self) -> dict[str, object]:
        return {
            'src_region': self.src_region,
            'dst_region': self.dst_region,
            'ball': self.ball,
            'dst_ball': self.dst_ball,
            'kind': self.kind,
            'cost': round(self.cost, 2),
            'src_at': [round(c, 2) for c in self.src_at],
            'dst_at': [round(c, 2) for c in self.dst_at],
            'part': self.part,
        }


@dataclass(frozen=True, slots=True)
class BreakInfo:
    """One synthetic `unknown` break along the settled guide path."""

    src_region: str | None
    dst_region: str | None
    ball: str
    src_at: Point3
    dst_at: Point3
    horiz_gap: float
    delta_y: float
    dist_3d: float
    near_parts: tuple[str, ...] = ()

    def to_dict(self) -> dict[str, object]:
        return {
            'src_region': self.src_region,
            'dst_region': self.dst_region,
            'ball': self.ball,
            'src_at': [round(c, 2) for c in self.src_at],
            'dst_at': [round(c, 2) for c in self.dst_at],
            'horiz_gap': round(self.horiz_gap, 2),
            'delta_y': round(self.delta_y, 2),
            'dist_3d': round(self.dist_3d, 2),
            'near_parts': list(self.near_parts),
        }


@dataclass(frozen=True, slots=True)
class MechanismImpact:
    """Counterfactual impact summary for one movable mechanism or transformer."""

    name: str
    kind: str
    status: str  # 'needed' | 'used_bypassable' | 'unused'
    mode: str  # 'lock' | 'without'
    base_breaks: int
    cf_breaks: int
    base_cost: float
    cf_cost: float
    causal_edge: str | None = None

    def to_dict(self) -> dict[str, object]:
        return {
            'name': self.name,
            'kind': self.kind,
            'status': self.status,
            'mode': self.mode,
            'base_breaks': self.base_breaks if self.base_breaks < INF_BREAKS else None,
            'cf_breaks': self.cf_breaks if self.cf_breaks < INF_BREAKS else None,
            'base_cost': round(self.base_cost, 1) if math.isfinite(self.base_cost) else None,
            'cf_cost': round(self.cf_cost, 1) if math.isfinite(self.cf_cost) else None,
            'causal_edge': self.causal_edge,
        }


@dataclass(frozen=True, slots=True)
class SectorAnalysis:
    """Structured static topology and counterfactual report for one sector."""

    sector: int
    start: Point3
    start_ball: str
    goal: Point3
    goal_balls: tuple[str, ...] | None
    start_region: str | None
    goal_regions: dict[str, str | None]
    reachable: bool
    breaks_count: int
    total_cost: float
    region_counts: dict[str, int]
    regions: tuple[RegionInfo, ...]
    links: tuple[RegionLink, ...]
    breaks: tuple[BreakInfo, ...]
    mechanisms: tuple[MechanismImpact, ...]
    path_kinds: tuple[str, ...]

    def to_dict(self) -> dict[str, object]:
        return {
            'sector': self.sector,
            'start': [round(c, 2) for c in self.start],
            'start_ball': self.start_ball,
            'goal': [round(c, 2) for c in self.goal],
            'goal_balls': list(self.goal_balls) if self.goal_balls is not None else None,
            'start_region': self.start_region,
            'goal_regions': dict(self.goal_regions),
            'reachable': self.reachable,
            'breaks_count': self.breaks_count if self.breaks_count < INF_BREAKS else None,
            'total_cost': round(self.total_cost, 1) if math.isfinite(self.total_cost) else None,
            'region_counts': dict(self.region_counts),
            'regions': [r.to_dict() for r in self.regions],
            'links': [lk.to_dict() for lk in self.links],
            'breaks': [br.to_dict() for br in self.breaks],
            'mechanisms': [m.to_dict() for m in self.mechanisms],
            'path_kinds': list(self.path_kinds),
        }


def _fmt_kind(kt: tuple) -> str:
    return '/'.join(_fmt_kind(p) if isinstance(p, tuple) else str(p) for p in kt)


def _nearby_parts(ways: Ways, a: Point3, b: Point3, radius: float = BY_PART) -> tuple[str, ...]:
    mid = ((a[0] + b[0]) * 0.5, (a[1] + b[1]) * 0.5, (a[2] + b[2]) * 0.5)
    cap = radius + math.dist(a, b) * 0.5
    found: list[tuple[float, str]] = []
    seen: set[str] = set()
    for pkind, pat in ways.loose:
        d = math.dist(pat, mid)
        if d <= cap and pkind not in seen:
            seen.add(pkind)
            found.append((d, pkind))
    for mapping in (ways.in_way, ways.on_top):
        for nd, pname in mapping.items():
            if nd in ways.dead:
                continue
            mod = pname.split(':', 1)[0]
            if mod in seen:
                continue
            d = math.dist(ways.place(nd), mid)
            if d <= cap:
                seen.add(mod)
                found.append((d, mod))
    found.sort()
    return tuple(name for _, name in found[:6])


def _break_infos_from_steps(
    ways: Ways,
    regs: RollingRegions,
    steps: Sequence[tuple[Node, Node, str, int]],
) -> list[BreakInfo]:
    out: list[BreakInfo] = []
    kinds = ways.kinds
    for u, v, ball, k_idx in steps:
        if kinds[k_idx][0] != 'unknown':
            continue
        pu, pv = ways.place(u), ways.place(v)
        dst_ball = ways.switch.get(v, ball)
        out.append(BreakInfo(
            src_region=regs.node_region[ball].get(u),
            dst_region=regs.node_region[dst_ball].get(v),
            ball=ball,
            src_at=pu,
            dst_at=pv,
            horiz_gap=math.hypot(pv[0] - pu[0], pv[2] - pu[2]),
            delta_y=pv[1] - pu[1],
            dist_3d=math.dist(pu, pv),
            near_parts=_nearby_parts(ways, pu, pv),
        ))
    return out


def describe_next_break(
    guide: Guide,
    at: Point3,
    ball: str,
    *,
    regions: RollingRegions | None = None,
) -> tuple[str | None, int, BreakInfo | None]:
    """Lightweight helper for solver failure logs: `(region_id, region_size, first_unknown_break)`."""
    ways = guide.ways
    regs = regions if regions is not None else rolling_regions(ways)
    rid = regs.region_at(at, ball, ways)
    rsize = regs.regions[ball][rid].size if (rid is not None and ball in regs.regions and rid in regs.regions[ball]) else 0
    steps = guide.steps(at, ball, math.inf)
    breaks = _break_infos_from_steps(ways, regs, steps)
    return rid, rsize, (breaks[0] if breaks else None)


def analyze_sector(
    ways: Ways,
    start: Point3,
    start_ball: str,
    goal: Point3,
    *,
    sector: int = 1,
    without: Collection[str] = (),
    lock: Collection[str] = (),
    goal_balls: frozenset[str] | None = None,
    evaluate_mechanisms: bool = True,
    max_regions: int = 40,
    max_links: int = 60,
) -> SectorAnalysis:
    """Build a static region/link/break/mechanism counterfactual report for one sector."""
    w = ways.without_mechanisms(without=without, lock=lock) if (without or lock) else ways
    regs = rolling_regions(w)
    g = Guide(w, goal, goal_balls=goal_balls)
    g.start_from(start, start_ball)
    base_breaks, base_cost = g.break_count(start, start_ball, exact=True)
    steps = g.steps(start, start_ball, math.inf)
    if base_breaks >= INF_BREAKS:
        # Also allow off-ground fallback so failure reports remain informative when start is slightly shifted.
        fb_breaks, fb_cost = g.break_count(start, start_ball, exact=False)
        if fb_breaks < INF_BREAKS:
            base_breaks, base_cost = fb_breaks, fb_cost
    reachable = base_breaks < INF_BREAKS and base_cost < NOWHERE

    start_reg = regs.region_at(start, start_ball, w)
    goal_at_ctr: Point3 = (goal[0], goal[1] + BALL_UP, goal[2])
    goal_regs = {b: regs.region_at(goal_at_ctr, b, w, reach=6) for b in BALLS}

    kinds = w.kinds
    path_kinds: list[str] = []
    for _, _, _, k_idx in steps:
        lbl = _fmt_kind(kinds[k_idx])
        if not path_kinds or path_kinds[-1] != lbl:
            path_kinds.append(lbl)

    breaks = _break_infos_from_steps(w, regs, steps)

    # Summarize unique best inter-region transitions across the settled path first, then static edges.
    best_links: dict[tuple[str, str, str, str, str], RegionLink] = {}

    def _add_link(u: Node, v: Node, ball: str, k_idx: int, cost: float) -> None:
        dst_ball = w.switch.get(v, ball)
        ru = regs.node_region[ball].get(u)
        rv = regs.node_region[dst_ball].get(v)
        if ru is None or rv is None or (ru == rv and dst_ball == ball):
            return
        kt = kinds[k_idx]
        inner = kt[2] if kt[0] == 'grade' else kt
        head = 'switch' if dst_ball != ball and inner[0] == 'roll' else inner[0]
        if head in ('roll', 'climb', 'fall') and dst_ball == ball:
            return
        part = inner[1] if head in ('ride', 'push', 'blocked launch', 'blocked lift') and len(inner) >= 2 else None
        lkey = (ru, rv, ball, dst_ball, head)
        prev = best_links.get(lkey)
        if prev is None or cost < prev.cost:
            best_links[lkey] = RegionLink(
                src_region=ru, dst_region=rv, ball=ball, dst_ball=dst_ball,
                kind=head, cost=cost, src_at=w.place(u), dst_at=w.place(v), part=part,
            )

    for u, v, ball, k_idx in steps:
        _add_link(u, v, ball, k_idx, math.dist(w.place(u), w.place(v)))
    for v, edges in w.back.items():
        if v in w.dead:
            continue
        for u, cost, k_idx in edges:
            if u in w.dead:
                continue
            kt = kinds[k_idx]
            head = kt[2][0] if kt[0] == 'grade' else kt[0]
            if head not in ('flight', 'blocked launch', 'ride', 'push') and v not in w.switch:
                continue
            for ball in BALLS:
                if Ways.flight_allowed(ball, kt):
                    _add_link(u, v, ball, k_idx, cost)
    for v, ledges in w.lifts.items():
        if v in w.dead:
            continue
        for u, cost, k_idx in ledges:
            if u not in w.dead:
                _add_link(u, v, 'Paper', k_idx, cost)

    links_sorted = sorted(
        best_links.values(),
        key=lambda lk: (lk.src_region, lk.dst_region, lk.ball, lk.kind),
    )[:max_links]

    # Collect compact top regions per ball (always including start & goal regions).
    pinned: set[str] = set()
    if start_reg:
        pinned.add(start_reg)
    for gr in goal_regs.values():
        if gr:
            pinned.add(gr)
    for br in breaks:
        if br.src_region:
            pinned.add(br.src_region)
        if br.dst_region:
            pinned.add(br.dst_region)
    all_regs: list[RegionInfo] = []
    for ball in BALLS:
        all_regs.extend(regs.regions[ball].values())
    all_regs.sort(key=lambda r: (r.region_id not in pinned, -r.size, r.region_id))
    kept_regs = tuple(all_regs[:max_regions])
    region_counts = {b: len(regs.regions[b]) for b in BALLS}

    # Counterfactual mechanism & transformer necessity evaluation.
    impacts: list[MechanismImpact] = []
    if evaluate_mechanisms:
        part_modules: dict[str, str] = {}
        for mapping in (w.in_way, w.on_top):
            for pname in mapping.values():
                mod = pname.split(':', 1)[0]
                part_modules.setdefault(mod, part_kind(pname))
        used_parts: dict[str, str] = {}
        used_trafos: dict[str, str] = {}
        for s_i, (u, v, ball, k_idx) in enumerate(steps):
            kt = kinds[k_idx]
            for nd in (u, v):
                pname = w.in_way.get(nd) or w.on_top.get(nd)
                if pname is not None:
                    mod = pname.split(':', 1)[0]
                    if mod not in used_parts:
                        nxt_desc = ''
                        for j in range(s_i + 1, min(len(steps), s_i + 40)):
                            jkt = kinds[steps[j][3]]
                            if jkt[0] in ('flight', 'lift', 'blocked lift', 'unknown'):
                                jp = w.place(steps[j][0])
                                nxt_desc = f' -> {_fmt_kind(jkt)} @ ({jp[0]:.0f},{jp[1]:.0f},{jp[2]:.0f})'
                                break
                        vp = w.place(v)
                        used_parts[mod] = f'{_fmt_kind(kt)} @ ({vp[0]:.0f},{vp[1]:.0f},{vp[2]:.0f}){nxt_desc}'
            dst_ball = w.switch.get(v, ball)
            if dst_ball != ball and w.trafo_names:
                vp = w.place(v)
                for tname, tat in w.trafo_names.items():
                    if math.dist((vp[0], vp[1] + BALL_UP, vp[2]), tat) < TRAFO_REACH:
                        if tname not in used_trafos:
                            used_trafos[tname] = f'switch {ball}->{dst_ball} @ ({vp[0]:.0f},{vp[1]:.0f},{vp[2]:.0f})'

        def _classify(cf_w: Ways, name: str, mkind: str, mode: str, causal: str | None) -> MechanismImpact:
            cg = Guide(cf_w, goal, goal_balls=goal_balls)
            cg.start_from(start, start_ball)
            cf_brk, cf_cost = cg.break_count(start, start_ball, exact=True)
            if cf_brk >= INF_BREAKS:
                fb_b, fb_c = cg.break_count(start, start_ball, exact=False)
                if fb_b < INF_BREAKS:
                    cf_brk, cf_cost = fb_b, fb_c
            if causal is None:
                status = 'unused'
            elif cf_brk > base_breaks or (not math.isfinite(cf_cost) and math.isfinite(base_cost)):
                status = 'needed'
            elif math.isfinite(base_cost) and cf_cost >= base_cost + _NEEDED_COST_GAP:
                status = 'needed'
            else:
                status = 'used_bypassable'
            return MechanismImpact(
                name=name, kind=mkind, status=status, mode=mode,
                base_breaks=base_breaks, cf_breaks=cf_brk,
                base_cost=base_cost, cf_cost=cf_cost, causal_edge=causal,
            )

        for mod, mkind in sorted(part_modules.items()):
            causal = used_parts.get(mod)
            if causal is not None:
                cf_w = w.without_mechanisms(lock={mod})
                impacts.append(_classify(cf_w, mod, mkind, 'lock', causal))
            else:
                impacts.append(MechanismImpact(
                    name=mod, kind=mkind, status='unused', mode='lock',
                    base_breaks=base_breaks, cf_breaks=base_breaks,
                    base_cost=base_cost, cf_cost=base_cost, causal_edge=None,
                ))
        for tname in sorted(w.trafo_names):
            tkind = tname.split('_')[2] if len(tname.split('_')) >= 3 else 'Trafo'
            causal = used_trafos.get(tname)
            if causal is not None:
                cf_w = w.without_mechanisms(without={tname})
                impacts.append(_classify(cf_w, tname, f'Trafo/{tkind}', 'without', causal))
            else:
                impacts.append(MechanismImpact(
                    name=tname, kind=f'Trafo/{tkind}', status='unused', mode='without',
                    base_breaks=base_breaks, cf_breaks=base_breaks,
                    base_cost=base_cost, cf_cost=base_cost, causal_edge=None,
                ))
        order_rank = {'needed': 0, 'used_bypassable': 1, 'unused': 2}
        impacts.sort(key=lambda m: (order_rank.get(m.status, 3), m.name))

    return SectorAnalysis(
        sector=sector,
        start=start,
        start_ball=start_ball,
        goal=goal,
        goal_balls=tuple(sorted(goal_balls)) if goal_balls is not None else None,
        start_region=start_reg,
        goal_regions=goal_regs,
        reachable=reachable,
        breaks_count=base_breaks,
        total_cost=base_cost,
        region_counts=region_counts,
        regions=kept_regs,
        links=tuple(links_sorted),
        breaks=tuple(breaks),
        mechanisms=tuple(impacts),
        path_kinds=tuple(path_kinds[:40]),
    )


# ---------------------------------------------------------------------------
# M4: Verified replay corridor (`segments.json`) & edge cost (`costs.json`)
# ---------------------------------------------------------------------------


def _classify_motion(label: str, command: str, s0: State, s1: State, dist_xz: float, dy: float) -> str:
    low = label.lower()
    if 'wait' in low:
        return 'wait'
    if 'settle' in low or 'brake' in low:
        return 'settle'
    if s0.ball and s1.ball and s0.ball != s1.ball:
        return 'switch'
    if 'lift' in low or (s0.ball == 'Paper' and dy >= 3.0):
        return 'lift'
    if 'push' in low or 'bridge' in low or 'switch' in low or 'stack' in low or 'arm' in low:
        return 'push'
    if 'flight' in low or 'jump' in low or 'glide' in low or dy <= -4.0:
        return 'flight'
    if command.startswith('step '):
        return 'wait' if dist_xz < 0.5 else 'keys'
    return 'roll'


def export_verified_segments(
    level_key: str | int,
    commands_list: Sequence[str],
    states: Sequence[State],
    *,
    labels_list: Sequence[str] = (),
    leg_meta: Sequence[tuple[int, int, int | None]] = (),
    first_sector: int = 1,
) -> dict[str, object]:
    """Build a schema-versioned `segments.json` document from a verified continuous replay.

    `states` has length `len(commands_list) + 1`: `states[0]` is right after the opening,
    and `states[i + 1]` is the observation immediately after executing `commands_list[i]`.
    Optional `leg_meta` entries are `(sector, command_count, sure_score)`.
    """
    if len(states) != len(commands_list) + 1:
        raise ValueError(
            f'states length ({len(states)}) must equal len(commands) + 1 ({len(commands_list) + 1})'
        )
    sure_by_sector: dict[int, int | None] = {}
    sector_by_cmd: list[int] = []
    for sec, count, sure_val in leg_meta:
        sure_by_sector[sec] = sure_val
        sector_by_cmd.extend([sec] * count)

    base_cp = states[0].checkpoints if states else 0
    segments: list[dict[str, object]] = []
    for idx, cmd in enumerate(commands_list):
        s0 = states[idx]
        s1 = states[idx + 1]
        sector = (
            sector_by_cmd[idx]
            if idx < len(sector_by_cmd)
            else first_sector + max(0, s0.checkpoints - base_cp)
        )
        lbl = labels_list[idx] if idx < len(labels_list) else ''
        dx = s1.at[0] - s0.at[0]
        dy = s1.at[1] - s0.at[1]
        dz = s1.at[2] - s0.at[2]
        dist_xz = math.hypot(dx, dz)
        frames = s1.frame - s0.frame
        motion = _classify_motion(lbl, cmd, s0, s1, dist_xz, dy)
        events: list[str] = []
        if s0.ball and s1.ball and s0.ball != s1.ball:
            events.append(f'trafo:{s0.ball}->{s1.ball}')
        if s1.checkpoints > s0.checkpoints:
            events.append(f'checkpoint:{sector}')
        if s1.finished and not s0.finished:
            events.append('finish')
        segments.append({
            'index': idx,
            'sector': sector,
            'label': lbl,
            'command': cmd,
            'motion': motion,
            'start_ball': s0.ball,
            'end_ball': s1.ball,
            'start_frame': s0.frame,
            'end_frame': s1.frame,
            'frames': frames,
            'start_at': [round(c, 3) for c in s0.at],
            'end_at': [round(c, 3) for c in s1.at],
            'start_speed': round(s0.speed, 4),
            'end_speed': round(s1.speed, 4),
            'dist_xz': round(dist_xz, 3),
            'delta_y': round(dy, 3),
            'events': events,
            'sure': sure_by_sector.get(sector),
            'provenance': 'measured',
        })
    return {
        'schema_version': 1,
        'provenance': 'measured',
        'level': str(level_key),
        'first_sector': first_sector,
        'start_frame': states[0].frame if states else 0,
        'total_frames': states[-1].frame if states else 0,
        'finished': bool(states[-1].finished) if states else False,
        'deaths': int(states[-1].deaths) if states else 0,
        'segments': segments,
    }


def export_edge_costs(segments_doc: dict[str, object]) -> dict[str, object]:
    """Derive a stable world-coordinate-keyed `costs.json` table from `export_verified_segments()`."""
    raw_lvl = str(segments_doc.get('level', 'custom'))
    lvl_tag = f'L{int(raw_lvl):02d}' if raw_lvl.isdigit() else raw_lvl.rsplit('/', 1)[-1]
    entries: dict[str, dict[str, object]] = {}
    counts: dict[str, int] = defaultdict(int)
    for seg in segments_doc.get('segments', ()):  # type: ignore[union-attr]
        s_at = seg['start_at']
        e_at = seg['end_at']
        b_char = _BALL_PREFIX.get(str(seg['start_ball']), '?')
        base_key = (
            f'{lvl_tag}/S{seg["sector"]}/{seg["motion"]}/{b_char}/'
            f'({round(s_at[0])},{round(s_at[1])},{round(s_at[2])})'
            f'->({round(e_at[0])},{round(e_at[1])},{round(e_at[2])})'
        )
        counts[base_key] += 1
        key = base_key if counts[base_key] == 1 else f'{base_key}#{counts[base_key]}'
        frames = int(seg['frames'])
        dist_xz = float(seg['dist_xz'])
        entries[key] = {
            'sector': int(seg['sector']),
            'motion': str(seg['motion']),
            'start_ball': seg['start_ball'],
            'end_ball': seg['end_ball'],
            'frames': frames,
            'dist_xz': round(dist_xz, 3),
            'delta_y': round(float(seg['delta_y']), 3),
            'start_speed': float(seg['start_speed']),
            'end_speed': float(seg['end_speed']),
            'avg_speed': round(dist_xz / frames, 4) if frames > 0 else 0.0,
            'provenance': 'measured',
        }
    return {
        'schema_version': 1,
        'provenance': 'measured',
        'level': raw_lvl,
        'total_frames': int(segments_doc.get('total_frames', 0)),
        'edges': entries,
    }
