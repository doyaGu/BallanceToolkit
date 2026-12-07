"""`level_graph.json` -> standard `schema_version: 1` `route.json` compiler front-end.

Emits standard `route.json` consumed by the single `ballance.route` compiler:
  1. Loads canonical order-independent graph (`ballance.plan.graph`).
  2. Routes explicit `routed_3d` edges jointly via `ballance.plan.router`.
  3. Assembles multi-deck hubs, vertical primitives, and all 4 decoy classes.
  4. Applies validated stable-ID `overrides` (erroring on conflicts).
  5. Runs Tier-2 exact compiler verification (`Layout` seams, `clashes`, CP sweep).
"""

from __future__ import annotations

import copy
import tempfile
from dataclasses import dataclass, field
from pathlib import Path
from typing import Any

from ..core.geometry import HEADINGS
from ..core.registry import Registry
from ..kit.floors import RISE
from ..route import editing
from ..route.assets import Assets
from ..route.clashes import clashes
from ..route.layout import Layout
from ..route.witness import compile_routes_witness
from .archetypes import PLAN_CATALOG
from .calibration import planner_identity
from .graph import CanonicalGraph, EdgeSpec, NodeSpec, PlanFailure, load_level_graph
from .router import CorridorRequest, PortPose, RoutedCorridor, plan_corridor_set


@dataclass
class PlanResult:
    route: dict[str, Any]
    graph_sha256: str
    planner_meta: dict[str, Any]
    corridors: dict[str, RoutedCorridor] = field(default_factory=dict)
    reroute_log: list[dict[str, Any]] = field(default_factory=list)


def apply_validated_overrides(route: dict[str, Any], overrides: dict[str, dict[str, Any]]) -> None:
    """Apply stable-ID overrides to generated `route.json`, raising explicit
    `PlanFailure('invalid_constraint', ...)` on orphan IDs or conflicting edits
    (NEVER silently discarding or overwriting author overrides)."""
    if not overrides:
        return
    by_id: dict[str, dict[str, Any]] = {}

    def _collect(pieces: list[dict[str, Any]]) -> None:
        for piece in pieces:
            piece_id = piece.get('id')
            if isinstance(piece_id, str) and piece_id:
                by_id[piece_id] = piece
            for branch in piece.get('branches', ()):
                _collect(branch.get('route', ()))

    for sector in route.get('sectors', ()):
        _collect(sector)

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
        for key in removed:
            edited.pop(key, None)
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


BRANCH_EMITTERS: Registry = Registry('plan_branch_emitter')
MAIN_EDGE_EMITTERS: Registry = Registry('plan_main_edge_emitter')
NODE_EMITTERS: Registry = Registry('plan_node_emitter')


def _resolve_branch_archetype(edge: EdgeSpec) -> str:
    if edge.kind == 'trafo_alcove':
        return 'trafo_alcove'
    if edge.role in BRANCH_EMITTERS:
        return edge.role
    raise PlanFailure(
        'invalid_constraint',
        f'edge {edge.edge_id!r}: unsupported branch role/kind ({edge.role}, {edge.kind})',
    )


@BRANCH_EMITTERS.decorator('alt_main')
def _emit_alt_main_branch(
    edge: EdgeSpec, graph: CanonicalGraph, side: str, branch: dict[str, Any], defaults: dict[str, Any]
) -> list[dict[str, Any]]:
    src_node = graph.nodes[edge.src]
    params = edge.params
    branch['to'] = edge.dst
    out_len = float(params.get('out_length', defaults['out_length']))
    mid_len = float(params.get('mid_length', defaults['mid_length']))
    in_len = float(params.get('in_length', out_len))
    turn_back = 'left' if side == 'right' else 'right'
    return [
        {'id': f'{edge.edge_id}__out', 'deck': src_node.deck, 'road': out_len},
        {'id': f'{edge.edge_id}__t1', 'deck': src_node.deck, 'turn': turn_back},
        {'id': f'{edge.edge_id}__mid', 'deck': src_node.deck, 'road': mid_len},
        {'id': f'{edge.edge_id}__t2', 'deck': src_node.deck, 'turn': turn_back},
        {'id': f'{edge.edge_id}__in', 'deck': src_node.deck, 'road': in_len},
    ]


@BRANCH_EMITTERS.decorator('trafo_alcove')
def _emit_trafo_alcove_branch(
    edge: EdgeSpec, graph: CanonicalGraph, _side: str, branch: dict[str, Any], defaults: dict[str, Any]
) -> list[dict[str, Any]]:
    src_node = graph.nodes[edge.src]
    params = edge.params
    branch['end_mode'] = 'deadend'
    trafo_kind = str(params.get('trafo', defaults['trafo'])).capitalize()
    return [
        {'id': f'{edge.edge_id}__r1', 'deck': src_node.deck, 'road': float(params.get('approach', defaults['approach']))},
        {'id': f'{edge.edge_id}__trafo', 'deck': src_node.deck, 'trafo': trafo_kind},
        {'id': f'{edge.edge_id}__pad', 'deck': src_node.deck, 'area': list(params.get('turnaround', defaults['turnaround']))},
    ]


@BRANCH_EMITTERS.decorator('decoy_deadend')
def _emit_deadend_branch(
    edge: EdgeSpec, graph: CanonicalGraph, _side: str, branch: dict[str, Any], defaults: dict[str, Any]
) -> list[dict[str, Any]]:
    src_node = graph.nodes[edge.src]
    params = edge.params
    branch['end_mode'] = 'deadend'
    branch['end_wall_offset'] = float(params.get('end_wall_offset', defaults['end_wall_offset']))
    chamber = list(params.get('chamber', defaults['chamber']))
    blocks = list(params.get('blocks', defaults['blocks']))
    return [
        {'id': f'{edge.edge_id}__road', 'deck': src_node.deck, 'road': float(params.get('approach', defaults['approach']))},
        {
            'id': f'{edge.edge_id}__chamber',
            'deck': src_node.deck,
            'area': chamber,
            'blocks': blocks,
        },
    ]


@BRANCH_EMITTERS.decorator('decoy_trap')
def _emit_trap_branch(
    edge: EdgeSpec, graph: CanonicalGraph, _side: str, branch: dict[str, Any], defaults: dict[str, Any]
) -> list[dict[str, Any]]:
    src_node = graph.nodes[edge.src]
    params = edge.params
    branch['end_mode'] = 'trap'
    branch['trap_mode'] = str(params.get('trap_mode', defaults['trap_mode']))
    if 'recovery_strategy' in params:
        branch['recovery_strategy'] = str(params['recovery_strategy'])
    return [
        {'id': f'{edge.edge_id}__road', 'deck': src_node.deck, 'road': float(params.get('approach', defaults['approach']))},
        {'id': f'{edge.edge_id}__rail', 'deck': src_node.deck, 'rail': float(params.get('rail_length', defaults['rail_length']))},
    ]


@BRANCH_EMITTERS.decorator('decoy_gate')
def _emit_gate_branch(
    edge: EdgeSpec, graph: CanonicalGraph, _side: str, branch: dict[str, Any], defaults: dict[str, Any]
) -> list[dict[str, Any]]:
    src_node = graph.nodes[edge.src]
    params = edge.params
    branch['end_mode'] = 'gate'
    gate_piece_id = f'{edge.edge_id}__gate'
    branch['gate'] = {
        'kind': str(params.get('gate_kind', defaults['gate_kind'])),
        'blocked_ball': str(params.get('blocked_ball', defaults['blocked_ball'])).capitalize(),
        'allowed_ball': str(params.get('allowed_ball', defaults['allowed_ball'])).capitalize(),
        'gate_piece': gate_piece_id,
    }
    return [
        {'id': f'{edge.edge_id}__near', 'deck': src_node.deck, 'road': float(params.get('approach', defaults['approach']))},
        {'id': gate_piece_id, 'deck': src_node.deck, 'module': str(params.get('module', defaults['module']))},
        {'id': f'{edge.edge_id}__far', 'deck': src_node.deck, 'road': float(params.get('far_length', defaults['far_length']))},
    ]


@BRANCH_EMITTERS.decorator('decoy_loopback')
def _emit_loopback_branch(
    edge: EdgeSpec, graph: CanonicalGraph, _side: str, branch: dict[str, Any], defaults: dict[str, Any]
) -> list[dict[str, Any]]:
    src_node = graph.nodes[edge.src]
    params = edge.params
    branch['end_mode'] = 'loopback'
    drop_height = float(params.get('drop', defaults['drop']))
    if params.get('drop_onto_target'):
        branch['landing'] = dict(
            params.get(
                'landing',
                {
                    'sector': src_node.sector,
                    'radius': float(params.get('landing_radius', 5.0)),
                },
            )
        )
        return [
            {'id': f'{edge.edge_id}__lip', 'deck': src_node.deck, 'road': float(params.get('lip', defaults['lip']))},
        ]
    land_deck = graph.nodes[edge.dst].deck if edge.dst else (src_node.deck - 1)
    if edge.dst and edge.dst in graph.nodes:
        drop_height = graph.decks[src_node.deck].y - graph.decks[land_deck].y
    branch['landing'] = {
        'sector': src_node.sector,
        'radius': float(params.get('landing_radius', defaults['landing_radius'])),
        'min_stable_frames': int(params.get('min_stable_frames', defaults['min_stable_frames'])),
    }
    return [
        {'id': f'{edge.edge_id}__entry', 'deck': src_node.deck, 'road': float(params.get('approach', defaults['approach']))},
        {
            'id': f'{edge.edge_id}__drop',
            'deck': land_deck,
            'drop_shaft': {
                'drop': drop_height,
                'lip': float(params.get('lip', defaults['lip'])),
                'gap': 0.0,
                'landing': list(params.get('landing_area', defaults['landing_area'])),
                'landing_radius': float(params.get('landing_radius', defaults['drop_landing_radius'])),
            },
            'exit': 'straight',
        },
        {'id': f'{edge.edge_id}__post', 'deck': land_deck, 'road': float(params.get('post_length', defaults['post_length']))},
    ]


def build_branch_piece_from_edge(
    edge: EdgeSpec,
    graph: CanonicalGraph,
    side: str,
    source_map: dict[str, dict[str, str]],
) -> dict[str, Any]:
    """Emit a standard Phase 2A/2B branch spec via `PLAN_CATALOG` + `BRANCH_EMITTERS`."""
    src_node = graph.nodes[edge.src]
    params = edge.params
    branch: dict[str, Any] = {
        'id': edge.edge_id,
        'side': side,
        'role': edge.role,
        'deck': src_node.deck,
    }
    if 'end_mode' in params:
        branch['end_mode'] = params['end_mode']
    if 'rise' in params:
        branch['rise'] = float(params['rise'])

    archetype = _resolve_branch_archetype(edge)
    defaults = PLAN_CATALOG.branch_defaults(archetype)
    route_pieces = BRANCH_EMITTERS.require(archetype)(edge, graph, side, branch, defaults)

    for route_piece in route_pieces:
        source_map[route_piece['id']] = {
            'graph_kind': 'edge',
            'graph_id': edge.edge_id,
            'role': edge.role,
        }
    branch['route'] = route_pieces
    return branch


def _route_3d_edges(
    graph: CanonicalGraph, max_expansions: int
) -> tuple[dict[str, RoutedCorridor], list[dict[str, Any]]]:
    routed_edges = [edge for edge in graph.edges if edge.kind == 'routed_3d']
    if not routed_edges:
        return {}, []
    corridor_reqs: list[CorridorRequest] = []
    for edge in routed_edges:
        src_node = graph.nodes[edge.src]
        dst_node = graph.nodes[edge.dst] if edge.dst is not None else None
        if dst_node is None or src_node.position is None or dst_node.position is None:
            raise PlanFailure(
                'invalid_constraint',
                f'routed_3d edge {edge.edge_id!r} requires explicit source and target node positions',
            )
        start_heading = src_node.heading or HEADINGS[graph.start_heading]
        goal_heading = dst_node.heading or start_heading
        corridor_reqs.append(
            CorridorRequest(
                edge_id=edge.edge_id,
                priority=edge.priority,
                start=PortPose(
                    src_node.position[0],
                    src_node.position[1],
                    src_node.position[2],
                    start_heading,
                    slope=src_node.slope,
                ),
                goal=PortPose(
                    dst_node.position[0],
                    dst_node.position[1],
                    dst_node.position[2],
                    goal_heading,
                    slope=dst_node.slope,
                ),
                ball_kind=edge.ball,
                surface=edge.surface,
                grid_step=float(edge.params.get('grid_step', 5.0)),
                vert_step=float(edge.params.get('vert_step', 2.5)),
                clearance_margin=float(edge.params.get('clearance_margin', 0.5)),
                sightline_penalty=float(edge.params.get('sightline_penalty', 0.0)),
                forbid_blind_spots=bool(edge.params.get('forbid_blind_spots', False)),
            )
        )
    obstacles = [(obs.obstacle_id, obs.box) for obs in graph.obstacles]
    return plan_corridor_set(corridor_reqs, obstacles, max_expansions=max_expansions)


@MAIN_EDGE_EMITTERS.decorator('road')
def _emit_main_road(
    main_edge: EdgeSpec,
    node: NodeSpec,
    _graph: CanonicalGraph,
    _routed_corridors: dict[str, RoutedCorridor],
    source_map: dict[str, dict[str, str]],
    edge_meta: dict[str, str],
) -> list[dict[str, Any]]:
    params = main_edge.params
    road_piece: dict[str, Any] = {
        'id': main_edge.edge_id,
        'deck': node.deck,
        'road': float(params.get('length', 15.0)),
    }
    if 'width' in params:
        road_piece['width'] = params['width']
    if 'drop' in params:
        road_piece['drop'] = float(params['drop'])
    if 'railings' in params:
        road_piece['railings'] = params['railings']
    emitted: list[dict[str, Any]] = [road_piece]
    source_map[main_edge.edge_id] = edge_meta
    for step_idx, sub in enumerate(params.get('steps', ())):
        sub_id = f'{main_edge.edge_id}__s{step_idx}'
        emitted.append({'id': sub_id, 'deck': node.deck, **sub})
        source_map[sub_id] = edge_meta
    return emitted


@MAIN_EDGE_EMITTERS.decorator('routed_3d')
def _emit_main_routed_3d(
    main_edge: EdgeSpec,
    node: NodeSpec,
    _graph: CanonicalGraph,
    routed_corridors: dict[str, RoutedCorridor],
    source_map: dict[str, dict[str, str]],
    edge_meta: dict[str, str],
) -> list[dict[str, Any]]:
    corridor = routed_corridors[main_edge.edge_id]
    source_map[main_edge.edge_id] = edge_meta
    return [
        {
            'id': main_edge.edge_id,
            'deck': node.deck,
            'floor_path': {
                'segments': corridor.segments,
                'width': corridor.width,
                'section': 'v',
            },
        }
    ]


@MAIN_EDGE_EMITTERS.decorator('drop_shaft')
def _emit_main_drop_shaft(
    main_edge: EdgeSpec,
    node: NodeSpec,
    graph: CanonicalGraph,
    _routed_corridors: dict[str, RoutedCorridor],
    source_map: dict[str, dict[str, str]],
    edge_meta: dict[str, str],
) -> list[dict[str, Any]]:
    params = main_edge.params
    dst_node = graph.nodes[main_edge.dst] if main_edge.dst else node
    drop_val = (
        graph.decks[node.deck].y - graph.decks[dst_node.deck].y
        if main_edge.dst
        else float(params.get('drop', 15.0))
    )
    emitted: list[dict[str, Any]] = [
        {
            'id': main_edge.edge_id,
            'deck': dst_node.deck,
            'drop_shaft': {
                'drop': drop_val,
                'lip': float(params.get('lip', 5.0)),
                'gap': float(params.get('gap', 0.0)),
                'landing': list(params.get('landing', [15, 15])),
                'landing_radius': float(params.get('landing_radius', 4.5)),
            },
            'exit': str(params.get('exit', 'straight')),
        }
    ]
    source_map[main_edge.edge_id] = edge_meta
    for step_idx, sub in enumerate(params.get('after_steps', ())):
        sub_id = f'{main_edge.edge_id}__after{step_idx}'
        emitted.append({'id': sub_id, 'deck': dst_node.deck, **sub})
        source_map[sub_id] = edge_meta
    return emitted


@MAIN_EDGE_EMITTERS.decorator('fan_shaft')
def _emit_main_fan_shaft(
    main_edge: EdgeSpec,
    node: NodeSpec,
    _graph: CanonicalGraph,
    _routed_corridors: dict[str, RoutedCorridor],
    source_map: dict[str, dict[str, str]],
    edge_meta: dict[str, str],
) -> list[dict[str, Any]]:
    params = main_edge.params
    source_map[main_edge.edge_id] = edge_meta
    return [
        {
            'id': main_edge.edge_id,
            'deck': node.deck,
            'fan_shaft': {
                'area': list(params.get('area', [15, 15])),
                'rise': float(params.get('rise', 15.0)),
                'fan_at': list(params.get('fan_at', [7.5, 0.0])),
            },
            'exit': str(params.get('exit', 'straight')),
        }
    ]


@MAIN_EDGE_EMITTERS.decorator('helix')
def _emit_main_helix(
    main_edge: EdgeSpec,
    node: NodeSpec,
    _graph: CanonicalGraph,
    _routed_corridors: dict[str, RoutedCorridor],
    source_map: dict[str, dict[str, str]],
    edge_meta: dict[str, str],
) -> list[dict[str, Any]]:
    params = main_edge.params
    source_map[main_edge.edge_id] = edge_meta
    return [
        {
            'id': main_edge.edge_id,
            'deck': node.deck,
            'helix': {
                'radius': float(params.get('radius', 14.0)),
                'turns': float(params.get('turns', 1.0)),
                'pitch': float(params.get('pitch', -15.0)),
                'direction': str(params.get('direction', 'right')),
                'surface': str(params.get('surface', 'floor')),
            },
        }
    ]


@MAIN_EDGE_EMITTERS.decorator('switchback')
def _emit_main_switchback(
    main_edge: EdgeSpec,
    node: NodeSpec,
    _graph: CanonicalGraph,
    _routed_corridors: dict[str, RoutedCorridor],
    source_map: dict[str, dict[str, str]],
    edge_meta: dict[str, str],
) -> list[dict[str, Any]]:
    params = main_edge.params
    source_map[main_edge.edge_id] = edge_meta
    return [
        {
            'id': main_edge.edge_id,
            'deck': node.deck,
            'switchback': {
                'legs': int(params.get('legs', 3)),
                'leg_length': float(params.get('leg_length', 25.0)),
                'leg_rise': float(params.get('leg_rise', 7.0)),
                'turn': str(params.get('turn', 'right')),
                'gap': float(params.get('gap', 5.0)),
            },
        }
    ]


@MAIN_EDGE_EMITTERS.decorator('gate_plates')
def _emit_main_gate_plates(
    main_edge: EdgeSpec,
    node: NodeSpec,
    _graph: CanonicalGraph,
    _routed_corridors: dict[str, RoutedCorridor],
    source_map: dict[str, dict[str, str]],
    edge_meta: dict[str, str],
) -> list[dict[str, Any]]:
    params = main_edge.params
    defaults = PLAN_CATALOG.branch_defaults('decoy_gate')
    near_id = f'{main_edge.edge_id}__near'
    far_id = f'{main_edge.edge_id}__far'
    emitted = [
        {'id': near_id, 'deck': node.deck, 'road': float(params.get('approach', defaults['approach']))},
        {'id': main_edge.edge_id, 'deck': node.deck, 'module': str(params.get('module', defaults['module']))},
        {'id': far_id, 'deck': node.deck, 'road': float(params.get('far_length', defaults['far_length']))},
    ]
    for item in emitted:
        source_map[item['id']] = edge_meta
    return emitted


def _emit_main_edge_pieces(
    main_edge: EdgeSpec,
    node: NodeSpec,
    graph: CanonicalGraph,
    routed_corridors: dict[str, RoutedCorridor],
    source_map: dict[str, dict[str, str]],
) -> list[dict[str, Any]]:
    edge_meta = {'graph_kind': 'edge', 'graph_id': main_edge.edge_id, 'role': 'main'}
    emitter = MAIN_EDGE_EMITTERS.get(main_edge.kind)
    if emitter is None:
        raise PlanFailure(
            'invalid_constraint',
            f'edge {main_edge.edge_id!r}: main edge kind {main_edge.kind!r} has no emitter',
        )
    return emitter(main_edge, node, graph, routed_corridors, source_map, edge_meta)


def _attach_node_branches(
    node: NodeSpec,
    area_piece: dict[str, Any],
    graph: CanonicalGraph,
    edges_by_src: dict[str, list[EdgeSpec]],
    source_map: dict[str, dict[str, str]],
    pending_loopbacks: list[tuple[dict[str, Any], str, bool]],
) -> None:
    branch_edges = sorted(
        (edge for edge in edges_by_src.get(node.node_id, ()) if edge.role != 'main'),
        key=lambda edge: (edge.priority, edge.edge_id),
    )
    if not branch_edges:
        return
    used_sides = {node.exit}
    free_sides = [side for side in ('left', 'right', 'straight') if side not in used_sides]
    branches_list: list[dict[str, Any]] = []
    for branch_edge in branch_edges:
        side = branch_edge.side
        if side is None:
            if not free_sides:
                raise PlanFailure(
                    'invalid_constraint',
                    f'node {node.node_id!r} has no free side left for branch {branch_edge.edge_id!r}',
                )
            side = free_sides.pop(0)
        elif side in used_sides:
            raise PlanFailure(
                'invalid_constraint',
                f'node {node.node_id!r}: side {side!r} already occupied before branch {branch_edge.edge_id!r}',
            )
        else:
            used_sides.add(side)
            if side in free_sides:
                free_sides.remove(side)
        branch_obj = build_branch_piece_from_edge(branch_edge, graph, side, source_map)
        if branch_edge.role == 'decoy_loopback':
            pending_loopbacks.append(
                (
                    branch_obj,
                    branch_edge.dst or '',
                    bool(branch_edge.params.get('drop_onto_target')),
                )
            )
        branches_list.append(branch_obj)
    area_piece['branches'] = branches_list


@NODE_EMITTERS.decorator('hub')
def _emit_hub_node(
    node: NodeSpec,
    graph: CanonicalGraph,
    edges_by_src: dict[str, list[EdgeSpec]],
    source_map: dict[str, dict[str, str]],
    pending_loopbacks: list[tuple[dict[str, Any], str, bool]],
) -> list[dict[str, Any]]:
    area_piece: dict[str, Any] = {
        'id': node.node_id,
        'name': node.node_id,
        'deck': node.deck,
        'area': [node.area[0], node.area[1]],
        'exit': node.exit,
    }
    if node.blocks:
        area_piece['blocks'] = [list(block) for block in node.blocks]
    _attach_node_branches(node, area_piece, graph, edges_by_src, source_map, pending_loopbacks)
    source_map[node.node_id] = {'graph_kind': 'node', 'graph_id': node.node_id}
    return [area_piece]


@NODE_EMITTERS.decorator('chamber')
def _emit_chamber_node(
    node: NodeSpec,
    graph: CanonicalGraph,
    edges_by_src: dict[str, list[EdgeSpec]],
    source_map: dict[str, dict[str, str]],
    pending_loopbacks: list[tuple[dict[str, Any], str, bool]],
) -> list[dict[str, Any]]:
    spec = PLAN_CATALOG.require_node_kind('chamber')
    area_piece: dict[str, Any] = {
        'id': node.node_id,
        'name': node.node_id,
        'deck': node.deck,
        'area': [node.area[0], node.area[1]],
        'exit': node.exit,
    }
    if spec.default_railings and spec.default_railings != 'none':
        area_piece['railings'] = spec.default_railings
    if node.blocks:
        area_piece['blocks'] = [list(block) for block in node.blocks]
    _attach_node_branches(node, area_piece, graph, edges_by_src, source_map, pending_loopbacks)
    source_map[node.node_id] = {'graph_kind': 'node', 'graph_id': node.node_id}
    return [area_piece]


@NODE_EMITTERS.decorator('trafo')
def _emit_trafo_node(
    node: NodeSpec,
    _graph: CanonicalGraph,
    _edges_by_src: dict[str, list[EdgeSpec]],
    source_map: dict[str, dict[str, str]],
    _pending_loopbacks: list[tuple[dict[str, Any], str, bool]],
) -> list[dict[str, Any]]:
    spec = PLAN_CATALOG.require_node_kind('trafo')
    ball = node.trafo or spec.default_ball
    if ball is None:
        return []
    source_map[node.node_id] = {'graph_kind': 'node', 'graph_id': node.node_id}
    return [{'id': node.node_id, 'deck': node.deck, 'trafo': ball}]


@NODE_EMITTERS.decorator('start', 'checkpoint', 'goal')
def _emit_marker_node(
    _node: NodeSpec,
    _graph: CanonicalGraph,
    _edges_by_src: dict[str, list[EdgeSpec]],
    _source_map: dict[str, dict[str, str]],
    _pending_loopbacks: list[tuple[dict[str, Any], str, bool]],
) -> list[dict[str, Any]]:
    return []


def _emit_sector_pieces(
    graph: CanonicalGraph,
    sector_num: int,
    edges_by_src: dict[str, list[EdgeSpec]],
    routed_corridors: dict[str, RoutedCorridor],
    source_map: dict[str, dict[str, str]],
    pending_loopbacks: list[tuple[dict[str, Any], str, bool]],
) -> list[dict[str, Any]]:
    sector_pieces: list[dict[str, Any]] = []
    for node in graph.ordered_sector_nodes(sector_num):
        node_emitter = NODE_EMITTERS.require(node.kind, context='plan node kind')
        sector_pieces.extend(
            node_emitter(node, graph, edges_by_src, source_map, pending_loopbacks)
        )

        main_edges = [
            edge
            for edge in edges_by_src.get(node.node_id, ())
            if edge.role == 'main' and edge.sector == sector_num
        ]
        if len(main_edges) > 1:
            raise PlanFailure(
                'invalid_constraint',
                f'node {node.node_id!r} has multiple main edges {[edge.edge_id for edge in main_edges]}',
            )
        if main_edges:
            sector_pieces.extend(
                _emit_main_edge_pieces(main_edges[0], node, graph, routed_corridors, source_map)
            )
    return sector_pieces


def _resolve_loopback_landings(
    route_out: dict[str, Any],
    pending_loopbacks: list[tuple[dict[str, Any], str, bool]],
) -> None:
    if not pending_loopbacks:
        return
    pre_layout = Layout(route_out)
    seg_by_name = {seg['name']: seg for seg in pre_layout.main_segments if seg.get('name')}
    branch_by_id = {rec['branch_id']: rec for rec in pre_layout.branch_records}
    for branch_obj, dst_name, drop_onto_target in pending_loopbacks:
        if drop_onto_target and dst_name in seg_by_name:
            target_seg = seg_by_name[dst_name]
            start_pos, end_pos = target_seg['start_pos'], target_seg['end_pos']
            cx = round((start_pos[0] + end_pos[0]) / 2.0, 4)
            cy = round(start_pos[1] - RISE, 4)
            cz = round((start_pos[2] + end_pos[2]) / 2.0, 4)
            heading = target_seg['end_heading']
            branch_obj['landing']['center'] = [cx, cy, cz]
            branch_obj['landing']['post_landing_point'] = [
                round(cx + heading[0] * 10.0, 4),
                cy,
                round(cz + heading[1] * 10.0, 4),
            ]
        else:
            record = branch_by_id.get(branch_obj['id'])
            if record is not None:
                drop_piece = next((p for p in record['pieces'] if p['what'] == 'drop_shaft'), None)
                post_piece = record['pieces'][-1]
                if drop_piece is not None:
                    end_pos = drop_piece['end_pos']
                    heading = drop_piece['end_heading']
                    cx = round(end_pos[0] - heading[0] * 7.5, 4)
                    cy = round(end_pos[1] - RISE, 4)
                    cz = round(end_pos[2] - heading[1] * 7.5, 4)
                    post_mid_x = round(
                        (post_piece['start_pos'][0] + post_piece['end_pos'][0]) / 2.0, 4
                    )
                    post_mid_z = round(
                        (post_piece['start_pos'][2] + post_piece['end_pos'][2]) / 2.0, 4
                    )
                    branch_obj['landing']['center'] = [cx, cy, cz]
                    branch_obj['landing']['post_landing_point'] = [post_mid_x, cy, post_mid_z]


def _verify_planned_route(route_out: dict[str, Any]) -> None:
    lay = Layout(route_out)
    balloon_errors = lay.finish_balloon_errors()
    if balloon_errors:
        raise PlanFailure(
            'invalid_constraint',
            f'planned route failed finish balloon weight check: {balloon_errors[0]}',
            details={'finish_balloon_errors': balloon_errors},
        )
    if lay.open_connections:
        raise PlanFailure(
            'invalid_constraint',
            f'planned route has {len(lay.open_connections)} disconnected port seam(s): '
            f'{lay.open_connections[0]}',
            details={'open_connections': lay.open_connections},
        )
    with tempfile.TemporaryDirectory(prefix='plan-exact-check-') as tmp:
        kinds = sorted({k for k, _, _ in lay.elements} | {k for k, _, _, _ in lay.modules})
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


def plan_level_graph(
    source: dict[str, Any] | Path,
    *,
    max_expansions: int = 2500,
    verify_exact: bool = True,
) -> PlanResult:
    """Compile a canonical `level_graph.json` into a single standard `route.json`."""
    graph = load_level_graph(source)
    ident = planner_identity()
    source_map: dict[str, dict[str, str]] = {}
    routed_corridors, reroute_log = _route_3d_edges(graph, max_expansions)

    edges_by_src: dict[str, list[EdgeSpec]] = {}
    for edge in graph.edges:
        edges_by_src.setdefault(edge.src, []).append(edge)

    sectors_out: list[list[dict[str, Any]]] = []
    pending_loopbacks: list[tuple[dict[str, Any], str, bool]] = []
    for sector_num in graph.sector_numbers():
        sector_pieces = _emit_sector_pieces(
            graph, sector_num, edges_by_src, routed_corridors, source_map, pending_loopbacks
        )
        if sector_pieces:
            sectors_out.append(sector_pieces)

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

    _resolve_loopback_landings(route_out, pending_loopbacks)
    apply_validated_overrides(route_out, graph.overrides)
    if verify_exact:
        _verify_planned_route(route_out)

    return PlanResult(
        route=route_out,
        graph_sha256=graph.graph_sha256,
        planner_meta=route_out['planner_meta'],
        corridors=routed_corridors,
        reroute_log=reroute_log,
    )
