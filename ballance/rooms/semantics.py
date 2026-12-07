"""Canonical gameplay semantics derivation and runway lint for `RoomBoard`."""

from __future__ import annotations

from typing import Any, Callable

from ..game.catalog import (
    FINISH_BALLOON_ALLOWED_BALLS,
    FINISH_BALLOON_FORBIDDEN_BALLS,
    FINISH_BALLOON_PREFERRED_BALLS,
)
from .catalog import ROOM_CATALOG
from .primitives import DIR_VEC, OPP_DIR, WALL_T, DirName

DIRECTED_LINK_KINDS = ROOM_CATALOG.directed_link_kinds
OPEN_PASSAGE_KINDS = ROOM_CATALOG.open_passage_kinds
LATCH_BRIDGE_KINDS = ROOM_CATALOG.latch_bridge_kinds
FREE_BALL_PASSABLE_KINDS = ROOM_CATALOG.free_ball_passable_kinds
DEFAULT_PUSH_BALLS = list(ROOM_CATALOG.geometry.default_push_balls)


def stopper_entity_id(tile_id: str, side: str) -> str:
    return f'board/stopper/{tile_id}/{side}'


def build_link_adjacency(
    links: list[Any],
    *,
    active_ids: set[str] | None = None,
    sector_filter: int | None = None,
) -> tuple[list[Any], dict[tuple[str, DirName], tuple[str, Any]], dict[tuple[str, str], DirName]]:
    """Build directed tile adjacency maps from public `board.links` without private lookups."""
    active_links: list[Any] = []
    adjacency: dict[tuple[str, DirName], tuple[str, Any]] = {}
    pair_direction: dict[tuple[str, str], DirName] = {}
    for link in links:
        if active_ids is not None and (link.u not in active_ids or link.v not in active_ids):
            continue
        if sector_filter is not None and link.sector != sector_filter:
            continue
        active_links.append(link)
        adjacency[(link.u, link.direction)] = (link.v, link)
        pair_direction[(link.u, link.v)] = link.direction
        if link.kind not in DIRECTED_LINK_KINDS:
            opp_dir = OPP_DIR[link.direction]
            adjacency[(link.v, opp_dir)] = (link.u, link)
            pair_direction[(link.v, link.u)] = opp_dir
    return active_links, adjacency, pair_direction


def check_board_runways(board: Any, max_pit_runway: float = 12.6) -> list[str]:
    """Static anti-jump physics lint: verify no collinear runway > max_pit_runway feeds a box_pit."""
    _, adjacency, _ = build_link_adjacency(board.links)
    warnings: list[str] = []
    for link in board.links:
        if link.kind != 'box_pit':
            continue
        dx, dz = DIR_VEC[link.direction]
        opp_dir = OPP_DIR[link.direction]
        for side_tile, back_dir in ((link.u, opp_dir), (link.v, link.direction)):
            current_tile = side_tile
            start_tile = board.tiles[current_tile]
            lip_sign = 1.0 if side_tile == link.u else -1.0
            lip_x = start_tile.cx + lip_sign * dx * (start_tile.size / 2.0)
            lip_z = start_tile.cz + lip_sign * dz * (start_tile.size / 2.0)
            visited = {current_tile}
            while True:
                neighbor = adjacency.get((current_tile, back_dir))
                if not neighbor or neighbor[1].kind not in OPEN_PASSAGE_KINDS:
                    break
                next_tile_id = neighbor[0]
                if next_tile_id in visited:
                    break
                visited.add(next_tile_id)
                current_tile = next_tile_id
            back_tile = board.tiles[current_tile]
            bdx, bdz = DIR_VEC[back_dir]
            back_wall_thickness = (
                (back_tile.size - back_tile.guide_width) / 2.0
                if back_tile.guide_width is not None
                else WALL_T
            )
            wall_inset = back_wall_thickness if back_dir not in back_tile.open_sides else 0.0
            ball_back_x = back_tile.cx + bdx * (back_tile.size / 2.0 - wall_inset - 2.0)
            ball_back_z = back_tile.cz + bdz * (back_tile.size / 2.0 - wall_inset - 2.0)
            runway = abs((lip_x - ball_back_x) * bdx + (lip_z - ball_back_z) * bdz)
            if runway > max_pit_runway:
                warnings.append(
                    f'JUMP-CHEESE RISK: box_pit {link.pit_id} side {side_tile} has straight '
                    f'runway={runway:.2f} > {max_pit_runway:.2f} (back tile={current_tile}); '
                    f'add a 90-degree turn or wall!'
                )
    return warnings


def _collect_edges_and_pits(
    board: Any,
    active_links: list[Any],
    adjacency: dict[tuple[str, DirName], tuple[str, Any]],
    latch_obj_map: dict[str, list[str]],
) -> tuple[list[dict[str, Any]], dict[str, dict[str, Any]]]:
    edges: list[dict[str, Any]] = []
    pits: dict[str, dict[str, Any]] = {}
    for link in active_links:
        spec = ROOM_CATALOG.require_link(link.kind)
        edges.append(
            {
                'entity_id': f'board/link/{link.u}/{link.direction}/{link.v}',
                'u': link.u,
                'v': link.v,
                'direction': link.direction,
                'raw_kind': link.kind,
                'kind': spec.edge_kind,
                'directed': spec.directed,
                'latch_id': link.latch_id,
                'pit_id': link.pit_id,
                'blocked_by_box_at': link.blocked_by_box_at,
                'box_passable': spec.box_passable,
                'free_ball_passable': spec.free_ball_passable,
                'sector': link.sector,
                'native_objects': sorted(latch_obj_map.get(link.latch_id, ())) if link.latch_id else [],
                'note': link.note,
            }
        )
        if link.kind == 'box_pit':
            assert link.pit_id
            entries: list[list[str]] = []
            behind_u = adjacency.get((link.u, OPP_DIR[link.direction]))
            if (
                behind_u
                and behind_u[1].kind in OPEN_PASSAGE_KINDS
                and link.direction not in board.tiles[link.u].stopper_sides
            ):
                entries.append([behind_u[0], link.u])
            behind_v = adjacency.get((link.v, link.direction))
            if (
                behind_v
                and behind_v[1].kind in OPEN_PASSAGE_KINDS
                and OPP_DIR[link.direction] not in board.tiles[link.v].stopper_sides
            ):
                entries.append([behind_v[0], link.v])
            pits[link.pit_id] = {
                'entity_id': f'board/pit/{link.pit_id}',
                'id': link.pit_id,
                'capacity': link.pit_capacity,
                'entries': entries,
                'push_balls': list(DEFAULT_PUSH_BALLS),
            }
    return edges, pits


def _classify_manual_pushes(
    rules: Any,
    active_ids: set[str],
    blocking_stoppers: Callable[[str, str, DirName | None], list[str]],
) -> tuple[list[dict[str, Any]], list[dict[str, Any]]]:
    legal: list[dict[str, Any]] = []
    blocked: list[dict[str, Any]] = []
    for rule in rules:
        if (
            rule.pusher_room not in active_ids
            or rule.from_room not in active_ids
            or rule.to_room not in active_ids
        ):
            continue
        blockers = blocking_stoppers(rule.from_room, rule.to_room, None)
        record = {
            'pusher_room': rule.pusher_room,
            'from_room': rule.from_room,
            'to_room': rule.to_room,
            'push_balls': list(rule.push_balls),
            'requires_latch': rule.requires_latch,
            'requires_pit': rule.requires_pit,
            'player_follows': rule.player_follows,
        }
        if blockers:
            blocked.append({**record, 'blocked_by': blockers})
        else:
            legal.append(record)
    return legal, blocked


def _collect_push_rules(
    board: Any,
    active_ids: set[str],
    sector_filter: int | None,
    adjacency: dict[tuple[str, DirName], tuple[str, Any]],
    blocking_stoppers: Callable[[str, str, DirName | None], list[str]],
) -> tuple[list[dict[str, Any]], list[dict[str, Any]], list[dict[str, Any]], list[dict[str, Any]]]:
    box_pushes, blocked_box_pushes = _classify_manual_pushes(
        getattr(board, 'manual_box_pushes', ()), active_ids, blocking_stoppers
    )
    free_ball_pushes, blocked_free_ball_pushes = _classify_manual_pushes(
        getattr(board, 'free_ball_pushes', ()), active_ids, blocking_stoppers
    )

    seen_box: set[tuple[str, str, str]] = {
        (rule['pusher_room'], rule['from_room'], rule['to_room']) for rule in box_pushes
    }
    seen_free_ball: set[tuple[str, str, str, str | None, str | None]] = {
        (
            rule['pusher_room'],
            rule['from_room'],
            rule['to_room'],
            rule['requires_latch'],
            rule['requires_pit'],
        )
        for rule in free_ball_pushes
    }

    for mid_tile in sorted(active_ids):
        for direction in ('+x', '-x', '+z', '-z'):
            opp_dir = OPP_DIR[direction]
            prev_neighbor = adjacency.get((mid_tile, opp_dir))
            next_neighbor = adjacency.get((mid_tile, direction))
            if not prev_neighbor or not next_neighbor:
                continue
            pusher_tile, prev_link = prev_neighbor
            target_tile, next_link = next_neighbor
            blockers = blocking_stoppers(mid_tile, target_tile, direction)

            if prev_link.kind in OPEN_PASSAGE_KINDS and next_link.kind == 'open':
                box_key = (pusher_tile, mid_tile, target_tile)
                record = {
                    'pusher_room': pusher_tile,
                    'from_room': mid_tile,
                    'to_room': target_tile,
                    'push_balls': list(DEFAULT_PUSH_BALLS),
                    'requires_latch': None,
                    'requires_pit': None,
                    'player_follows': True,
                }
                if blockers:
                    blocked_box_pushes.append({**record, 'blocked_by': blockers})
                elif box_key not in seen_box:
                    seen_box.add(box_key)
                    box_pushes.append(record)

            if (
                prev_link.kind in FREE_BALL_PASSABLE_KINDS
                and next_link.kind in FREE_BALL_PASSABLE_KINDS
            ):
                if (
                    prev_link.kind == 'box_pit'
                    and next_link.kind == 'box_pit'
                    and prev_link.pit_id != next_link.pit_id
                ):
                    continue
                if (
                    prev_link.kind in LATCH_BRIDGE_KINDS
                    and next_link.kind in LATCH_BRIDGE_KINDS
                    and prev_link.latch_id != next_link.latch_id
                ):
                    continue
                req_pit = (
                    next_link.pit_id
                    if next_link.kind == 'box_pit'
                    else (prev_link.pit_id if prev_link.kind == 'box_pit' else None)
                )
                req_latch = (
                    next_link.latch_id
                    if next_link.kind in LATCH_BRIDGE_KINDS
                    else (prev_link.latch_id if prev_link.kind in LATCH_BRIDGE_KINDS else None)
                )
                fb_key = (pusher_tile, mid_tile, target_tile, req_latch, req_pit)
                record = {
                    'pusher_room': pusher_tile,
                    'from_room': mid_tile,
                    'to_room': target_tile,
                    'push_balls': list(DEFAULT_PUSH_BALLS),
                    'requires_latch': req_latch,
                    'requires_pit': req_pit,
                    'player_follows': True,
                }
                if blockers:
                    blocked_free_ball_pushes.append({**record, 'blocked_by': blockers})
                elif fb_key not in seen_free_ball:
                    seen_free_ball.add(fb_key)
                    free_ball_pushes.append(record)

    for chute in board.chutes:
        if (
            chute.pusher_tile not in active_ids
            or chute.box_tile not in active_ids
            or chute.landing_tile not in active_ids
        ):
            continue
        if sector_filter is not None and chute.sector != sector_filter:
            continue
        record = {
            'pusher_room': chute.pusher_tile,
            'from_room': chute.box_tile,
            'to_room': chute.landing_tile,
            'push_balls': ['Wood', 'Stone'],
            'requires_latch': None,
            'requires_pit': None,
            'player_follows': False,
        }
        if chute.kind == 'ball':
            free_ball_pushes.append(record)
        else:
            box_pushes.append(record)

    return box_pushes, blocked_box_pushes, free_ball_pushes, blocked_free_ball_pushes


def derive_board_semantics(
    board: Any,
    *,
    room_ids: set[str] | None = None,
    sector_filter: int | None = None,
    native_bindings: dict[str, Any] | None = None,
) -> dict[str, Any]:
    """Derive canonical gameplay semantics (stable entity IDs, legal/blocked pushes,
    pit entries, switches, latches, and native object bindings) directly from `board`."""
    active_ids = set(board.tiles.keys()) if room_ids is None else set(room_ids)
    bindings = native_bindings or {}
    stopper_obj_map: dict[str, list[str]] = bindings.get('stoppers', {})
    box_obj_map: dict[int, str] = bindings.get('boxes', {})
    free_ball_obj_map: dict[str, str] = bindings.get('free_balls', {})
    checkpoint_obj_map: dict[str, list[str]] = bindings.get('checkpoints', {})
    latch_obj_map: dict[str, list[str]] = bindings.get('latches', {})

    active_links, adjacency, pair_direction = build_link_adjacency(
        board.links, active_ids=active_ids, sector_filter=sector_filter
    )

    def _blocking_stoppers(
        mid_id: str, target_id: str, direction: DirName | None = None
    ) -> list[str]:
        resolved_dir = direction if direction is not None else pair_direction.get((mid_id, target_id))
        if resolved_dir is None:
            return []
        blockers: list[str] = []
        if resolved_dir in board.tiles[mid_id].stopper_sides:
            blockers.append(stopper_entity_id(mid_id, resolved_dir))
        if OPP_DIR[resolved_dir] in board.tiles[target_id].stopper_sides:
            blockers.append(stopper_entity_id(target_id, OPP_DIR[resolved_dir]))
        return sorted(set(blockers))

    stoppers = [
        {
            'entity_id': stopper_entity_id(tile_id, side),
            'tile': tile_id,
            'side': side,
            'sector': board.tiles[tile_id].sector,
            'native_objects': sorted(stopper_obj_map.get(stopper_entity_id(tile_id, side), ())),
        }
        for tile_id in sorted(active_ids)
        for side in sorted(board.tiles[tile_id].stopper_sides)
    ]

    edges, pits = _collect_edges_and_pits(board, active_links, adjacency, latch_obj_map)
    box_pushes, blocked_box_pushes, free_ball_pushes, blocked_free_ball_pushes = _collect_push_rules(
        board, active_ids, sector_filter, adjacency, _blocking_stoppers
    )

    boxes = [
        {
            'entity_id': f'board/box/{idx + 1:02d}',
            'start_tile': start_tile,
            'sector': board.tiles[start_tile].sector,
            'native_object': box_obj_map.get(idx),
        }
        for idx, start_tile in enumerate(board.box_starts)
        if start_tile in active_ids
        and (sector_filter is None or board.tiles[start_tile].sector == sector_filter)
    ]
    free_balls = [
        {
            'entity_id': f'board/free_ball/{free_ball.id}',
            'id': free_ball.id,
            'kind': free_ball.kind,
            'start_room': free_ball.start_room,
            'sector': board.tiles[free_ball.start_room].sector,
            'native_object': free_ball_obj_map.get(free_ball.id),
        }
        for free_ball in board.free_balls
        if free_ball.start_room in active_ids
        and (sector_filter is None or board.tiles[free_ball.start_room].sector == sector_filter)
    ]
    switches = [
        {
            'entity_id': f'board/switch/{switch.id}',
            'id': switch.id,
            'latch_id': switch.latch_id,
            'room': switch.room,
            'player_balls': list(switch.player_balls),
            'needs_free_ball_kind': switch.needs_free_ball_kind,
            'free_ball_room': switch.free_ball_room,
            'sector': board.tiles[switch.room].sector,
        }
        for switch in board.switches
        if switch.room in active_ids
        and (switch.free_ball_room is None or switch.free_ball_room in active_ids)
        and (sector_filter is None or board.tiles[switch.room].sector == sector_filter)
    ]
    checkpoints = [
        {
            'entity_id': f'board/checkpoint/{idx}',
            'tile': tile_id,
            'direction': cp_dir,
            'sector_before': sector_before,
            'sector_after': sector_after,
            'native_objects': sorted(checkpoint_obj_map.get(tile_id, ())),
        }
        for idx, (tile_id, cp_dir, sector_before, sector_after) in enumerate(
            sorted(board.checkpoints, key=lambda cp: cp[2]), start=1
        )
        if tile_id in active_ids
    ]

    return {
        'schema_version': 1,
        'kind': 'room_board',
        'name': board.name,
        'start_tile': board.start_tile,
        'goal_tile': board.goal_tile,
        'start_ball': board.start_ball,
        'goal_allowed_balls': list(FINISH_BALLOON_ALLOWED_BALLS),
        'goal_forbidden_balls': list(FINISH_BALLOON_FORBIDDEN_BALLS),
        'goal_preferred_balls': list(FINISH_BALLOON_PREFERRED_BALLS),
        'tiles': [
            {
                'entity_id': f'board/tile/{tile.id}',
                'id': tile.id,
                'center': [tile.cx, tile.cy, tile.cz],
                'size': tile.size,
                'deck': tile.deck,
                'sector': tile.sector,
                'trafo': tile.trafo,
                'can_fall': tile.can_fall,
                'open_sides': sorted(tile.open_sides),
                'lintel_sides': sorted(tile.lintel_sides),
                'stopper_sides': sorted(tile.stopper_sides),
                'note': tile.note,
            }
            for tile in board.tiles.values()
            if tile.id in active_ids
        ],
        'edges': edges,
        'stoppers': stoppers,
        'boxes': boxes,
        'free_balls': free_balls,
        'pits': list(pits.values()),
        'switches': switches,
        'checkpoints': checkpoints,
        'box_pushes': box_pushes,
        'blocked_box_pushes': blocked_box_pushes,
        'free_ball_pushes': free_ball_pushes,
        'blocked_free_ball_pushes': blocked_free_ball_pushes,
    }
