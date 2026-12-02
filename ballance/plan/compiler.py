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
from ..kit.floors import RISE
from ..route import editing
from ..route.assets import Assets
from ..route.clashes import clashes
from ..route.layout import Layout
from ..route.witness import compile_routes_witness
from .calibration import planner_identity
from .graph import CanonicalGraph, EdgeSpec, PlanFailure, load_level_graph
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


def build_branch_piece_from_edge(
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

    routed_edges = [e for e in graph.edges if e.kind == 'routed_3d']
    if routed_edges:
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

    sectors_out: list[list[dict[str, Any]]] = []
    edges_by_src: dict[str, list[EdgeSpec]] = {}
    for e in graph.edges:
        edges_by_src.setdefault(e.src, []).append(e)

    pending_loopbacks: list[tuple[dict[str, Any], str, bool]] = []

    for sec_num in graph.sector_numbers():
        sec_nodes = graph.ordered_sector_nodes(sec_num)
        sec_pieces: list[dict[str, Any]] = []
        for node in sec_nodes:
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
                        br_obj = build_branch_piece_from_edge(be, graph, side, source_map)
                        if be.role == 'decoy_loopback':
                            pending_loopbacks.append((br_obj, be.dst or '', bool(be.params.get('drop_onto_target'))))
                        branches_list.append(br_obj)
                    area_piece['branches'] = branches_list
                source_map[node.node_id] = {'graph_kind': 'node', 'graph_id': node.node_id}
                sec_pieces.append(area_piece)
            elif node.kind == 'trafo' and node.trafo is not None:
                sec_pieces.append({'id': node.node_id, 'deck': node.deck, 'trafo': node.trafo})
                source_map[node.node_id] = {'graph_kind': 'node', 'graph_id': node.node_id}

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
                        ep = drop_p['end_pos']
                        hdg = drop_p['end_heading']
                        cx = round(ep[0] - hdg[0] * 7.5, 4)
                        cy = round(ep[1] - RISE, 4)
                        cz = round(ep[2] - hdg[1] * 7.5, 4)
                        post_mid_x = round((post_p['start_pos'][0] + post_p['end_pos'][0]) / 2.0, 4)
                        post_mid_z = round((post_p['start_pos'][2] + post_p['end_pos'][2]) / 2.0, 4)
                        br_obj['landing']['center'] = [cx, cy, cz]
                        br_obj['landing']['post_landing_point'] = [post_mid_x, cy, post_mid_z]

    apply_validated_overrides(route_out, graph.overrides)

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
