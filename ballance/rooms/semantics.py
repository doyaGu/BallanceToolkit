"""Canonical gameplay semantics derivation and runway lint for `RoomBoard`."""

from __future__ import annotations

from typing import Any

from .primitives import DIR_VEC, OPP_DIR, WALL_T, DirName


def stopper_entity_id(tile_id: str, side: str) -> str:
    return f'board/stopper/{tile_id}/{side}'


def check_board_runways(board: Any, max_pit_runway: float = 12.6) -> list[str]:
    """Static anti-jump physics lint: verify no collinear runway > max_pit_runway feeds a box_pit."""
    warnings: list[str] = []
    for lk in board.links:
        if lk.kind != 'box_pit':
            continue
        dx, dz = DIR_VEC[lk.direction]
        opp = OPP_DIR[lk.direction]
        for side_tile, back_dir in ((lk.u, opp), (lk.v, lk.direction)):
            cur = side_tile
            t_start = board.tiles[cur]
            lip_x = t_start.cx + (dx if side_tile == lk.u else -dx) * (t_start.size / 2.0)
            lip_z = t_start.cz + (dz if side_tile == lk.u else -dz) * (t_start.size / 2.0)
            visited = {cur}
            while True:
                nxt_info = board._adj_dir.get((cur, back_dir))
                if not nxt_info or nxt_info[1].kind not in ('open', 'lintel'):
                    break
                nxt_id = nxt_info[0]
                if nxt_id in visited:
                    break
                visited.add(nxt_id)
                cur = nxt_id
            t_back = board.tiles[cur]
            bdx, bdz = DIR_VEC[back_dir]
            back_wt = (
                (t_back.size - t_back.guide_width) / 2.0
                if t_back.guide_width is not None
                else WALL_T
            )
            wall_inset = back_wt if back_dir not in t_back.open_sides else 0.0
            ball_back_x = t_back.cx + bdx * (t_back.size / 2.0 - wall_inset - 2.0)
            ball_back_z = t_back.cz + bdz * (t_back.size / 2.0 - wall_inset - 2.0)
            runway = abs((lip_x - ball_back_x) * bdx + (lip_z - ball_back_z) * bdz)
            if runway > max_pit_runway:
                warnings.append(
                    f'JUMP-CHEESE RISK: box_pit {lk.pit_id} side {side_tile} has straight '
                    f'runway={runway:.2f} > {max_pit_runway:.2f} (back tile={cur}); '
                    f'add a 90-degree turn or wall!'
                )
    return warnings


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
    fb_obj_map: dict[str, str] = bindings.get('free_balls', {})
    cp_obj_map: dict[str, list[str]] = bindings.get('checkpoints', {})
    latch_obj_map: dict[str, list[str]] = bindings.get('latches', {})

    active_links = []
    adj_local: dict[tuple[str, DirName], tuple[str, Any]] = {}
    pair_dir: dict[tuple[str, str], DirName] = {}
    for lk in board.links:
        if lk.u not in active_ids or lk.v not in active_ids:
            continue
        if sector_filter is not None and lk.sector != sector_filter:
            continue
        active_links.append(lk)
        adj_local[(lk.u, lk.direction)] = (lk.v, lk)
        pair_dir[(lk.u, lk.v)] = lk.direction
        if lk.kind not in ('drop', 'paper_lift'):
            opp_d = OPP_DIR[lk.direction]
            adj_local[(lk.v, opp_d)] = (lk.u, lk)
            pair_dir[(lk.v, lk.u)] = opp_d

    def _blocking_stoppers(mid_id: str, target_id: str, dname: DirName | None = None) -> list[str]:
        direction = dname if dname is not None else pair_dir.get((mid_id, target_id))
        if direction is None:
            return []
        blockers: list[str] = []
        if direction in board.tiles[mid_id].stopper_sides:
            blockers.append(stopper_entity_id(mid_id, direction))
        if OPP_DIR[direction] in board.tiles[target_id].stopper_sides:
            blockers.append(stopper_entity_id(target_id, OPP_DIR[direction]))
        return sorted(set(blockers))

    stoppers: list[dict[str, Any]] = []
    for tid in sorted(active_ids):
        t = board.tiles[tid]
        for side in sorted(t.stopper_sides):
            eid = stopper_entity_id(tid, side)
            stoppers.append(
                {
                    'entity_id': eid,
                    'tile': tid,
                    'side': side,
                    'sector': t.sector,
                    'native_objects': sorted(stopper_obj_map.get(eid, ())),
                }
            )

    edges: list[dict[str, Any]] = []
    pits: dict[str, dict[str, Any]] = {}
    for lk in active_links:
        ekind = 'open' if lk.kind == 'lintel' else lk.kind
        edges.append(
            {
                'entity_id': f'board/link/{lk.u}/{lk.direction}/{lk.v}',
                'u': lk.u,
                'v': lk.v,
                'direction': lk.direction,
                'raw_kind': lk.kind,
                'kind': ekind,
                'directed': lk.kind in ('drop', 'paper_lift'),
                'latch_id': lk.latch_id,
                'pit_id': lk.pit_id,
                'blocked_by_box_at': lk.blocked_by_box_at,
                'box_passable': lk.kind == 'open',
                'free_ball_passable': lk.kind
                in ('open', 'lintel', 'box_pit', 'drawbridge', 'switch_bridge'),
                'sector': lk.sector,
                'native_objects': sorted(latch_obj_map.get(lk.latch_id, ())) if lk.latch_id else [],
                'note': lk.note,
            }
        )
        if lk.kind == 'box_pit':
            assert lk.pit_id
            entries: list[list[str]] = []
            behind_u = adj_local.get((lk.u, OPP_DIR[lk.direction]))
            if (
                behind_u
                and behind_u[1].kind in ('open', 'lintel')
                and lk.direction not in board.tiles[lk.u].stopper_sides
            ):
                entries.append([behind_u[0], lk.u])
            behind_v = adj_local.get((lk.v, lk.direction))
            if (
                behind_v
                and behind_v[1].kind in ('open', 'lintel')
                and OPP_DIR[lk.direction] not in board.tiles[lk.v].stopper_sides
            ):
                entries.append([behind_v[0], lk.v])
            pits[lk.pit_id] = {
                'entity_id': f'board/pit/{lk.pit_id}',
                'id': lk.pit_id,
                'capacity': lk.pit_capacity,
                'entries': entries,
                'push_balls': ['Wood', 'Stone'],
            }

    box_pushes: list[dict[str, Any]] = []
    blocked_box_pushes: list[dict[str, Any]] = []
    fb_pushes: list[dict[str, Any]] = []
    blocked_fb_pushes: list[dict[str, Any]] = []

    for r in getattr(board, 'manual_box_pushes', ()):
        if r.pusher_room in active_ids and r.from_room in active_ids and r.to_room in active_ids:
            blockers = _blocking_stoppers(r.from_room, r.to_room)
            rec = {
                'pusher_room': r.pusher_room,
                'from_room': r.from_room,
                'to_room': r.to_room,
                'push_balls': list(r.push_balls),
                'requires_latch': r.requires_latch,
                'requires_pit': r.requires_pit,
                'player_follows': r.player_follows,
            }
            if blockers:
                blocked_box_pushes.append({**rec, 'blocked_by': blockers})
            else:
                box_pushes.append(rec)

    for r in getattr(board, 'free_ball_pushes', ()):
        if r.pusher_room in active_ids and r.from_room in active_ids and r.to_room in active_ids:
            blockers = _blocking_stoppers(r.from_room, r.to_room)
            rec = {
                'pusher_room': r.pusher_room,
                'from_room': r.from_room,
                'to_room': r.to_room,
                'push_balls': list(r.push_balls),
                'requires_latch': r.requires_latch,
                'requires_pit': r.requires_pit,
                'player_follows': r.player_follows,
            }
            if blockers:
                blocked_fb_pushes.append({**rec, 'blocked_by': blockers})
            else:
                fb_pushes.append(rec)

    seen_box: set[tuple[str, str, str]] = {
        (r['pusher_room'], r['from_room'], r['to_room']) for r in box_pushes
    }
    seen_fb: set[tuple[str, str, str, str | None, str | None]] = {
        (r['pusher_room'], r['from_room'], r['to_room'], r['requires_latch'], r['requires_pit'])
        for r in fb_pushes
    }
    for mid in sorted(active_ids):
        for dname in ('+x', '-x', '+z', '-z'):
            opp = OPP_DIR[dname]
            prev_info = adj_local.get((mid, opp))
            next_info = adj_local.get((mid, dname))
            if not prev_info or not next_info:
                continue
            p_tile, p_lk = prev_info
            t_tile, t_lk = next_info
            blockers = _blocking_stoppers(mid, t_tile, dname)
            if p_lk.kind in ('open', 'lintel') and t_lk.kind == 'open':
                key = (p_tile, mid, t_tile)
                rec = {
                    'pusher_room': p_tile,
                    'from_room': mid,
                    'to_room': t_tile,
                    'push_balls': ['Wood', 'Stone'],
                    'requires_latch': None,
                    'requires_pit': None,
                    'player_follows': True,
                }
                if blockers:
                    blocked_box_pushes.append({**rec, 'blocked_by': blockers})
                elif key not in seen_box:
                    seen_box.add(key)
                    box_pushes.append(rec)
            if p_lk.kind in ('open', 'lintel', 'box_pit', 'drawbridge', 'switch_bridge') and t_lk.kind in (
                'open',
                'lintel',
                'box_pit',
                'drawbridge',
                'switch_bridge',
            ):
                if p_lk.kind == 'box_pit' and t_lk.kind == 'box_pit' and p_lk.pit_id != t_lk.pit_id:
                    continue
                if (
                    p_lk.kind in ('drawbridge', 'switch_bridge')
                    and t_lk.kind in ('drawbridge', 'switch_bridge')
                    and p_lk.latch_id != t_lk.latch_id
                ):
                    continue
                req_pit = (
                    t_lk.pit_id
                    if t_lk.kind == 'box_pit'
                    else (p_lk.pit_id if p_lk.kind == 'box_pit' else None)
                )
                req_latch = (
                    t_lk.latch_id
                    if t_lk.kind in ('drawbridge', 'switch_bridge')
                    else (p_lk.latch_id if p_lk.kind in ('drawbridge', 'switch_bridge') else None)
                )
                fb_key = (p_tile, mid, t_tile, req_latch, req_pit)
                rec = {
                    'pusher_room': p_tile,
                    'from_room': mid,
                    'to_room': t_tile,
                    'push_balls': ['Wood', 'Stone'],
                    'requires_latch': req_latch,
                    'requires_pit': req_pit,
                    'player_follows': True,
                }
                if blockers:
                    blocked_fb_pushes.append({**rec, 'blocked_by': blockers})
                elif fb_key not in seen_fb:
                    seen_fb.add(fb_key)
                    fb_pushes.append(rec)

    for ch in board.chutes:
        if (
            ch.pusher_tile not in active_ids
            or ch.box_tile not in active_ids
            or ch.landing_tile not in active_ids
        ):
            continue
        if sector_filter is not None and ch.sector != sector_filter:
            continue
        rec = {
            'pusher_room': ch.pusher_tile,
            'from_room': ch.box_tile,
            'to_room': ch.landing_tile,
            'push_balls': ['Wood', 'Stone'],
            'requires_latch': None,
            'requires_pit': None,
            'player_follows': False,
        }
        if ch.kind == 'ball':
            fb_pushes.append(rec)
        else:
            box_pushes.append(rec)

    boxes = [
        {
            'entity_id': f'board/box/{idx + 1:02d}',
            'start_tile': br,
            'sector': board.tiles[br].sector,
            'native_object': box_obj_map.get(idx),
        }
        for idx, br in enumerate(board.box_starts)
        if br in active_ids and (sector_filter is None or board.tiles[br].sector == sector_filter)
    ]
    free_balls = [
        {
            'entity_id': f'board/free_ball/{fb.id}',
            'id': fb.id,
            'kind': fb.kind,
            'start_room': fb.start_room,
            'sector': board.tiles[fb.start_room].sector,
            'native_object': fb_obj_map.get(fb.id),
        }
        for fb in board.free_balls
        if fb.start_room in active_ids
        and (sector_filter is None or board.tiles[fb.start_room].sector == sector_filter)
    ]
    switches = [
        {
            'entity_id': f'board/switch/{sw.id}',
            'id': sw.id,
            'latch_id': sw.latch_id,
            'room': sw.room,
            'player_balls': list(sw.player_balls),
            'needs_free_ball_kind': sw.needs_free_ball_kind,
            'free_ball_room': sw.free_ball_room,
            'sector': board.tiles[sw.room].sector,
        }
        for sw in board.switches
        if sw.room in active_ids
        and (sw.free_ball_room is None or sw.free_ball_room in active_ids)
        and (sector_filter is None or board.tiles[sw.room].sector == sector_filter)
    ]
    checkpoints = [
        {
            'entity_id': f'board/checkpoint/{idx}',
            'tile': tid,
            'direction': cdir,
            'sector_before': s_before,
            'sector_after': s_after,
            'native_objects': sorted(cp_obj_map.get(tid, ())),
        }
        for idx, (tid, cdir, s_before, s_after) in enumerate(
            sorted(board.checkpoints, key=lambda c: c[2]), start=1
        )
        if tid in active_ids
    ]

    return {
        'schema_version': 1,
        'kind': 'room_board',
        'name': board.name,
        'start_tile': board.start_tile,
        'goal_tile': board.goal_tile,
        'start_ball': board.start_ball,
        'tiles': [
            {
                'entity_id': f'board/tile/{t.id}',
                'id': t.id,
                'center': [t.cx, t.cy, t.cz],
                'size': t.size,
                'deck': t.deck,
                'sector': t.sector,
                'trafo': t.trafo,
                'can_fall': t.can_fall,
                'open_sides': sorted(t.open_sides),
                'lintel_sides': sorted(t.lintel_sides),
                'stopper_sides': sorted(t.stopper_sides),
                'note': t.note,
            }
            for t in board.tiles.values()
            if t.id in active_ids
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
        'free_ball_pushes': fb_pushes,
        'blocked_free_ball_pushes': blocked_fb_pushes,
    }
