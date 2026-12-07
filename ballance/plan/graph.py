"""Canonical `level_graph.json` schema parser, validator, and order-independent normalizer.

Guarantees:
  - Shuffling input list orders (`decks`, `nodes`, `edges`, `obstacles`,
    `overrides`) produces identical canonical structures and SHA-256 digests.
  - Illegal constraints (duplicate IDs, unknown nodes/decks, cross-sector
    walkable loopbacks, invalid roles/modes, calibration bound violations) fail
    immediately with `PlanFailure(kind='invalid_constraint', ...)`.
"""

from __future__ import annotations

import hashlib
import json
import math
from dataclasses import dataclass, field
from pathlib import Path
from typing import Any

from ..core.diagnostics import Diagnostic
from ..core.geometry import HEADINGS
from ..core.path import number
from ..game.catalog import finish_balloon_ball_error
from .archetypes import PLAN_CATALOG
from .calibration import VALID_BALLS, validate_grade, validate_vertical_primitive

VALID_NODE_KINDS = PLAN_CATALOG.node_kinds
VALID_EDGE_ROLES = PLAN_CATALOG.edge_roles
VALID_EDGE_KINDS = PLAN_CATALOG.edge_kinds


class PlanFailure(ValueError):
    """Structured 3-class planner failure:
      - `invalid_constraint`: authored constraint or override itself is illegal.
      - `priority_conflict`: individually feasible edges mutually block even after
        bounded local backtracking/re-routing (never misreported as unsolvable).
      - `budget_exhausted`: search hit node expansion budget before proving
        unreachability (never misreported as unsolvable).
    """

    VALID_KINDS = ('invalid_constraint', 'priority_conflict', 'budget_exhausted')

    def __init__(self, kind: str, message: str, *, details: dict[str, Any] | None = None) -> None:
        if kind not in self.VALID_KINDS:
            raise ValueError(f'unknown PlanFailure kind {kind!r}')
        self.kind = kind
        self.message = message
        self.details = dict(details or {})
        super().__init__(f'[{kind}] {message}')

    def to_dict(self) -> dict[str, Any]:
        return {'kind': self.kind, 'message': self.message, 'details': self.details}

    def to_diagnostic(self) -> Diagnostic:
        return Diagnostic(
            severity='error',
            code=self.kind,
            category='plan',
            message=self.message,
            details=self.details,
        )


@dataclass(frozen=True)
class DeckSpec:
    deck_id: int
    y: float


@dataclass(frozen=True)
class ObstacleSpec:
    obstacle_id: str
    box: tuple[float, float, float, float, float, float]


@dataclass(frozen=True)
class NodeSpec:
    node_id: str
    sector: int
    deck: int
    kind: str
    order: int
    area: tuple[float, float] = (20.0, 20.0)
    exit: str = 'straight'
    trafo: str | None = None
    blocks: tuple[tuple[float, float, float], ...] = ()
    position: tuple[float, float, float] | None = None
    heading: tuple[float, float] | None = None
    slope: float = 0.0


@dataclass(frozen=True)
class EdgeSpec:
    edge_id: str
    src: str
    dst: str | None
    sector: int
    role: str
    kind: str
    priority: int
    ball: str
    surface: str
    side: str | None
    params: dict[str, Any] = field(default_factory=dict)


@dataclass(frozen=True)
class CanonicalGraph:
    name: str
    start_x: float
    start_z: float
    start_heading: str
    start_ball: str
    decks: dict[int, DeckSpec]
    obstacles: tuple[ObstacleSpec, ...]
    nodes: dict[str, NodeSpec]
    edges: tuple[EdgeSpec, ...]
    death_zones: dict[str, Any]
    overrides: dict[str, dict[str, Any]]
    graph_sha256: str

    def ordered_sector_nodes(self, sector: int) -> list[NodeSpec]:
        return sorted(
            (n for n in self.nodes.values() if n.sector == sector),
            key=lambda n: (n.order, n.node_id),
        )

    def sector_numbers(self) -> list[int]:
        return sorted({n.sector for n in self.nodes.values()})


def _canonical_dict_for_hash(
    *,
    name: str,
    start: dict[str, Any],
    decks: list[DeckSpec],
    obstacles: list[ObstacleSpec],
    nodes: list[NodeSpec],
    edges: list[EdgeSpec],
    death_zones: dict[str, Any],
    overrides: dict[str, Any],
) -> dict[str, Any]:
    return {
        'schema_version': 1,
        'name': name,
        'start': start,
        'decks': [{'id': d.deck_id, 'y': d.y} for d in sorted(decks, key=lambda x: x.deck_id)],
        'obstacles': [
            {'id': o.obstacle_id, 'box': list(o.box)}
            for o in sorted(obstacles, key=lambda x: x.obstacle_id)
        ],
        'nodes': [
            {
                'id': n.node_id,
                'sector': n.sector,
                'deck': n.deck,
                'kind': n.kind,
                'order': n.order,
                'area': list(n.area),
                'exit': n.exit,
                'trafo': n.trafo,
                'blocks': [list(b) for b in n.blocks],
                'position': list(n.position) if n.position is not None else None,
                'heading': list(n.heading) if n.heading is not None else None,
                'slope': n.slope,
            }
            for n in sorted(nodes, key=lambda x: x.node_id)
        ],
        'edges': [
            {
                'id': e.edge_id,
                'from': e.src,
                'to': e.dst,
                'sector': e.sector,
                'role': e.role,
                'kind': e.kind,
                'priority': e.priority,
                'ball': e.ball,
                'surface': e.surface,
                'side': e.side,
                'params': e.params,
            }
            for e in sorted(edges, key=lambda x: (x.priority, x.edge_id))
        ],
        'death_zones': death_zones,
        'overrides': {k: overrides[k] for k in sorted(overrides)},
    }


def load_level_graph(source: dict[str, Any] | Path) -> CanonicalGraph:
    """Parse, validate, and canonicalize a `level_graph.json` object or file path."""
    if isinstance(source, Path):
        raw = json.loads(source.read_text(encoding='utf-8'))
    elif isinstance(source, dict):
        raw = source
    else:
        raise PlanFailure('invalid_constraint', 'level_graph must be a JSON object or Path')

    if raw.get('schema_version') != 1:
        raise PlanFailure(
            'invalid_constraint',
            f'unsupported level_graph schema_version {raw.get("schema_version")!r}; expected 1',
        )

    name = str(raw.get('name') or 'Planned_Level')
    start_raw = raw.get('start') or {}
    if not isinstance(start_raw, dict):
        raise PlanFailure('invalid_constraint', 'start must be an object')
    start_x = number(start_raw.get('x', 0.0), 'start.x')
    start_z = number(start_raw.get('z', 0.0), 'start.z')
    start_heading = str(start_raw.get('heading', '+x'))
    if start_heading not in HEADINGS:
        raise PlanFailure('invalid_constraint', f'unknown start heading {start_heading!r}')
    start_ball = str(start_raw.get('ball', 'Wood')).capitalize()
    if start_ball not in VALID_BALLS:
        raise PlanFailure('invalid_constraint', f'unknown start ball {start_ball!r}')

    # 1. Decks
    raw_decks = raw.get('decks')
    if not isinstance(raw_decks, list) or not raw_decks:
        raise PlanFailure('invalid_constraint', 'level_graph requires a non-empty "decks" list')
    decks_by_id: dict[int, DeckSpec] = {}
    for item in raw_decks:
        if not isinstance(item, dict) or 'id' not in item or 'y' not in item:
            raise PlanFailure('invalid_constraint', 'each deck needs integer "id" and numeric "y"')
        did = item['id']
        if type(did) is not int:
            raise PlanFailure('invalid_constraint', f'deck id must be int, got {did!r}')
        if did in decks_by_id:
            raise PlanFailure('invalid_constraint', f'duplicate deck id {did}')
        decks_by_id[did] = DeckSpec(deck_id=did, y=number(item['y'], f'deck[{did}].y'))

    # 2. Obstacles
    obstacles_by_id: dict[str, ObstacleSpec] = {}
    for item in raw.get('obstacles', ()):
        if not isinstance(item, dict) or not item.get('id') or not isinstance(item.get('box'), list) or len(item['box']) != 6:
            raise PlanFailure('invalid_constraint', 'each obstacle needs "id" and 6-element "box"')
        oid = str(item['id'])
        if oid in obstacles_by_id:
            raise PlanFailure('invalid_constraint', f'duplicate obstacle id {oid!r}')
        bx = tuple(number(v, f'obstacle[{oid}].box') for v in item['box'])
        if any(bx[k] >= bx[k + 1] for k in (0, 2, 4)):
            raise PlanFailure('invalid_constraint', f'obstacle {oid!r} box bounds must increase')
        obstacles_by_id[oid] = ObstacleSpec(obstacle_id=oid, box=bx)

    # 3. Nodes
    raw_nodes = raw.get('nodes')
    if not isinstance(raw_nodes, list) or not raw_nodes:
        raise PlanFailure('invalid_constraint', 'level_graph requires a non-empty "nodes" list')
    nodes_by_id: dict[str, NodeSpec] = {}
    for item in raw_nodes:
        if not isinstance(item, dict) or not item.get('id'):
            raise PlanFailure('invalid_constraint', 'each node needs a non-empty string "id"')
        nid = str(item['id'])
        if nid in nodes_by_id:
            raise PlanFailure('invalid_constraint', f'duplicate node id {nid!r}')
        sec = item.get('sector')
        if type(sec) is not int or sec < 1:
            raise PlanFailure('invalid_constraint', f'node {nid!r}: sector must be int >= 1')
        did = item.get('deck')
        if type(did) is not int or did not in decks_by_id:
            raise PlanFailure('invalid_constraint', f'node {nid!r}: unknown deck {did!r}')
        kind = str(item.get('kind', 'hub'))
        if kind not in VALID_NODE_KINDS:
            raise PlanFailure('invalid_constraint', f'node {nid!r}: unknown kind {kind!r}')
        order = item.get('order', 0)
        if type(order) is not int:
            raise PlanFailure('invalid_constraint', f'node {nid!r}: order must be int')
        area_raw = item.get('area', [20.0, 20.0])
        if not isinstance(area_raw, (list, tuple)) or len(area_raw) != 2:
            raise PlanFailure('invalid_constraint', f'node {nid!r}: area needs [along, across]')
        area = (number(area_raw[0], f'node[{nid}].area[0]'), number(area_raw[1], f'node[{nid}].area[1]'))
        exit_side = str(item.get('exit', 'straight'))
        if exit_side not in ('straight', 'left', 'right'):
            raise PlanFailure('invalid_constraint', f'node {nid!r}: invalid exit {exit_side!r}')
        trafo = item.get('trafo')
        if trafo is not None:
            trafo = str(trafo).capitalize()
            if trafo not in VALID_BALLS:
                raise PlanFailure('invalid_constraint', f'node {nid!r}: invalid trafo {trafo!r}')
        blocks_raw = item.get('blocks', ())
        blocks = tuple(
            (number(b[0], 'block[0]'), number(b[1], 'block[1]'), number(b[2], 'block[2]'))
            for b in blocks_raw
        )
        pos_raw = item.get('position')
        pos = None
        if pos_raw is not None:
            if not isinstance(pos_raw, (list, tuple)) or len(pos_raw) != 3:
                raise PlanFailure('invalid_constraint', f'node {nid!r}: position needs [x, y, z]')
            pos = tuple(number(v, f'node[{nid}].position') for v in pos_raw)
        hdg_raw = item.get('heading')
        hdg = None
        if hdg_raw is not None:
            if isinstance(hdg_raw, str):
                if hdg_raw not in HEADINGS:
                    raise PlanFailure('invalid_constraint', f'node {nid!r}: unknown heading {hdg_raw!r}')
                hdg = HEADINGS[hdg_raw]
            elif isinstance(hdg_raw, (list, tuple)) and len(hdg_raw) == 2:
                hdg = (number(hdg_raw[0], 'heading[0]'), number(hdg_raw[1], 'heading[1]'))
                if abs(math.hypot(*hdg) - 1.0) > 1e-5:
                    raise PlanFailure('invalid_constraint', f'node {nid!r}: heading must be unit vector')
            else:
                raise PlanFailure('invalid_constraint', f'node {nid!r}: invalid heading')
        slope = number(item.get('slope', 0.0), f'node[{nid}].slope')
        nodes_by_id[nid] = NodeSpec(
            node_id=nid,
            sector=sec,
            deck=did,
            kind=kind,
            order=order,
            area=area,
            exit=exit_side,
            trafo=trafo,
            blocks=blocks,
            position=pos,
            heading=hdg,
            slope=slope,
        )

    # 4. Edges
    raw_edges = raw.get('edges')
    if not isinstance(raw_edges, list) or not raw_edges:
        raise PlanFailure('invalid_constraint', 'level_graph requires a non-empty "edges" list')
    edges_by_id: dict[str, EdgeSpec] = {}
    for item in raw_edges:
        if not isinstance(item, dict) or not item.get('id'):
            raise PlanFailure('invalid_constraint', 'each edge needs a non-empty string "id"')
        eid = str(item['id'])
        if eid in edges_by_id:
            raise PlanFailure('invalid_constraint', f'duplicate edge id {eid!r}')
        src = str(item.get('from') or '')
        dst = None if item.get('to') is None else str(item['to'])
        if src not in nodes_by_id:
            raise PlanFailure('invalid_constraint', f'edge {eid!r}: unknown source node {src!r}')
        if dst is not None and dst not in nodes_by_id:
            raise PlanFailure('invalid_constraint', f'edge {eid!r}: unknown target node {dst!r}')
        src_node = nodes_by_id[src]
        dst_node = nodes_by_id[dst] if dst is not None else None
        sec = item.get('sector', src_node.sector)
        if type(sec) is not int or sec < 1:
            raise PlanFailure('invalid_constraint', f'edge {eid!r}: sector must be int >= 1')
        role = str(item.get('role', 'main'))
        if role not in VALID_EDGE_ROLES:
            raise PlanFailure('invalid_constraint', f'edge {eid!r}: unknown role {role!r}')
        kind = str(item.get('kind', 'road'))
        if kind not in VALID_EDGE_KINDS:
            raise PlanFailure('invalid_constraint', f'edge {eid!r}: unknown kind {kind!r}')
        edge_spec = PLAN_CATALOG.require_edge_kind(kind)
        if role not in edge_spec.allowed_roles:
            raise PlanFailure(
                'invalid_constraint',
                f'edge {eid!r}: kind {kind!r} does not support role {role!r} '
                f'(allowed: {sorted(edge_spec.allowed_roles)})',
            )
        priority = item.get('priority', 1 if role == 'main' else 2)
        if type(priority) is not int:
            raise PlanFailure('invalid_constraint', f'edge {eid!r}: priority must be int')
        ball = str(item.get('ball', start_ball)).capitalize()
        if ball not in VALID_BALLS:
            raise PlanFailure('invalid_constraint', f'edge {eid!r}: unknown ball {ball!r}')
        surface = str(item.get('surface', 'floor_path' if kind == 'routed_3d' else 'narrow_v_road'))
        side = item.get('side')
        if side is not None and side not in ('straight', 'left', 'right'):
            raise PlanFailure('invalid_constraint', f'edge {eid!r}: invalid side {side!r}')
        params = dict(item.get('params') or {})

        # Cross-sector walkable loopback/rejoin boundary check (aligned with Phase 2A).
        if role != 'main' and dst_node is not None and dst_node.sector != src_node.sector:
            raise PlanFailure(
                'invalid_constraint',
                f'edge {eid!r} ({role}): cross-sector walkable branch/loopback forbidden '
                f'(sector {src_node.sector} -> sector {dst_node.sector})',
            )
        if role == 'decoy_loopback':
            lsec = params.get('landing_sector', src_node.sector)
            if int(lsec) != src_node.sector:
                raise PlanFailure(
                    'invalid_constraint',
                    f'edge {eid!r}: cross-sector decoy_loopback forbidden '
                    f'(sector {src_node.sector} -> sector {lsec})',
                )

        # Calibration constraint checks (fail fast as invalid_constraint!).
        if kind == 'road' and 'length' in params and 'drop' in params:
            length = number(params['length'], f'edge[{eid}].length')
            drop = number(params['drop'], f'edge[{eid}].drop')
            if length <= 0:
                raise PlanFailure('invalid_constraint', f'edge {eid!r}: road length must be positive')
            grade_err = validate_grade(ball, surface, -drop / length)
            if grade_err:
                raise PlanFailure('invalid_constraint', f'edge {eid!r}: {grade_err}')
        elif kind == 'drop_shaft':
            if dst_node is not None:
                drop_val = decks_by_id[src_node.deck].y - decks_by_id[dst_node.deck].y
            else:
                drop_val = number(params.get('drop', 0.0), f'edge[{eid}].drop')
            verr = validate_vertical_primitive(ball, 'drop_shaft', drop=drop_val)
            if verr:
                raise PlanFailure('invalid_constraint', f'edge {eid!r}: {verr}')
        elif kind == 'fan_shaft':
            rise_val = number(params.get('rise', 0.0), f'edge[{eid}].rise')
            verr = validate_vertical_primitive(ball, 'fan_shaft', rise=rise_val)
            if verr:
                raise PlanFailure('invalid_constraint', f'edge {eid!r}: {verr}')
        elif kind == 'helix':
            rad_val = number(params.get('radius', 14.0), f'edge[{eid}].radius')
            pitch_val = number(params.get('pitch', 12.0), f'edge[{eid}].pitch')
            verr = validate_vertical_primitive(ball, 'helix', radius=rad_val, pitch=pitch_val)
            if verr:
                raise PlanFailure('invalid_constraint', f'edge {eid!r}: {verr}')
        elif kind == 'switchback':
            leg_rise = number(params.get('leg_rise', 7.0), f'edge[{eid}].leg_rise')
            leg_len = number(params.get('leg_length', 25.0), f'edge[{eid}].leg_length')
            if leg_len <= 0:
                raise PlanFailure('invalid_constraint', f'edge {eid!r}: switchback leg_length must be positive')
            verr = validate_vertical_primitive(ball, 'switchback', leg_rise=leg_rise)
            if verr:
                raise PlanFailure('invalid_constraint', f'edge {eid!r}: {verr}')
            grade_err = validate_grade(ball, surface, leg_rise / leg_len)
            if grade_err:
                raise PlanFailure('invalid_constraint', f'edge {eid!r}: {grade_err}')

        if role in ('main', 'alt_main') and dst_node is not None and dst_node.kind == 'goal':
            balloon_err = finish_balloon_ball_error(ball)
            if balloon_err is not None:
                raise PlanFailure(
                    'invalid_constraint',
                    f'edge {eid!r} enters goal {dst!r} with forbidden ball: {balloon_err}',
                    details={'edge_id': eid, 'goal_id': dst, 'ball': ball},
                )

        edges_by_id[eid] = EdgeSpec(
            edge_id=eid,
            src=src,
            dst=dst,
            sector=sec,
            role=role,
            kind=kind,
            priority=priority,
            ball=ball,
            surface=surface,
            side=side,
            params=params,
        )

    trafo_default = PLAN_CATALOG.require_node_kind('trafo').default_ball
    spine_ball = start_ball
    for sec_num in sorted({n.sector for n in nodes_by_id.values()}):
        sec_nodes = sorted(
            (n for n in nodes_by_id.values() if n.sector == sec_num),
            key=lambda n: (n.order, n.node_id),
        )
        for node in sec_nodes:
            if node.kind == 'trafo':
                tball = node.trafo or trafo_default
                if tball is not None:
                    spine_ball = tball
    spine_balloon_err = finish_balloon_ball_error(spine_ball)
    if spine_balloon_err is not None:
        raise PlanFailure(
            'invalid_constraint',
            f'planned main route reaches finish balloon with forbidden ball: {spine_balloon_err}',
            details={'ball': spine_ball},
        )

    death_zones = dict(raw.get('death_zones') or {'mode': 'layered', 'slab_order': 'first'})
    overrides = dict(raw.get('overrides') or {})
    if not isinstance(overrides, dict):
        raise PlanFailure('invalid_constraint', 'overrides must be a dict mapping entity_id -> patch')

    sorted_decks = sorted(decks_by_id.values(), key=lambda d: d.deck_id)
    sorted_obstacles = tuple(sorted(obstacles_by_id.values(), key=lambda o: o.obstacle_id))
    sorted_nodes = [nodes_by_id[k] for k in sorted(nodes_by_id)]
    sorted_edges = tuple(sorted(edges_by_id.values(), key=lambda e: (e.priority, e.edge_id)))

    canon_payload = _canonical_dict_for_hash(
        name=name,
        start={'x': start_x, 'z': start_z, 'heading': start_heading, 'ball': start_ball},
        decks=sorted_decks,
        obstacles=list(sorted_obstacles),
        nodes=sorted_nodes,
        edges=list(sorted_edges),
        death_zones=death_zones,
        overrides=overrides,
    )
    graph_sha = hashlib.sha256(
        json.dumps(canon_payload, sort_keys=True, separators=(',', ':'), allow_nan=False).encode('utf-8')
    ).hexdigest()

    return CanonicalGraph(
        name=name,
        start_x=start_x,
        start_z=start_z,
        start_heading=start_heading,
        start_ball=start_ball,
        decks={d.deck_id: d for d in sorted_decks},
        obstacles=sorted_obstacles,
        nodes={n.node_id: n for n in sorted_nodes},
        edges=sorted_edges,
        death_zones=death_zones,
        overrides={k: overrides[k] for k in sorted(overrides)},
        graph_sha256=graph_sha,
    )
