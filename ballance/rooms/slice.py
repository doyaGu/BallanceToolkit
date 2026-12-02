"""Phase 1A hybrid room vertical slice: route-connected grid room, stoppers, and semantics.

A single author ``room`` specification inside ``route.json`` simultaneously emits:
1. Playable retail-compatible geometry (floor slabs with Shadow isolation, masonry
   walls in STONE_BLOCK_GROUPS, invisible Phys_FloorStopper slabs in STOPPER_GROUPS,
   native P_Box elements, and entry/exit funnels connected through route.ports.Port).
2. A build/verify-only ``gameplay_semantics.json`` artifact binding stable logical
   entity IDs (room, tiles, links, stoppers, boxes, checkpoints) to exact native
   manifest object names and compiled push-rule transitions.
"""

from __future__ import annotations

from collections import deque
from dataclasses import replace
import math
import re
from typing import Any

from ..core.geometry import at, back_of
from ..core.obj import Mesh
from ..game.measures import ELEMENT_LIFT, FUNNEL
from ..kit.floors import NARROW, REPEAT, RISE, WALL
from ..kit.pieces import funnel
from ..route import ports
from ..route.ports import Port, Section, cardinal

DEFAULT_TILE_SIZE = 7.5
WALL_THICKNESS = 0.65
WALL_HEIGHT = 6.5
STOPPER_THICKNESS = 0.3
STOPPER_Y_BOTTOM = 0.1
STOPPER_Y_TOP = 4.5
FLOOR_DEPTH = WALL

DIR_VEC: dict[str, tuple[int, int]] = {
    '+x': (1, 0),
    '-x': (-1, 0),
    '+z': (0, 1),
    '-z': (0, -1),
}
OPP_DIR: dict[str, str] = {'+x': '-x', '-x': '+x', '+z': '-z', '-z': '+z'}
VEC_DIR: dict[tuple[int, int], str] = {v: k for k, v in DIR_VEC.items()}

_ID_RE = re.compile(r'^[A-Za-z0-9][A-Za-z0-9_.-]*$')


def _validate_id(value: Any, label: str) -> str:
    if not isinstance(value, str) or not _ID_RE.fullmatch(value):
        raise ValueError(f'{label} must be a non-empty stable identifier, got {value!r}')
    return value


def _validate_dir(value: Any, label: str) -> str:
    if not isinstance(value, str) or value not in DIR_VEC:
        raise ValueError(f'{label} must be one of {sorted(DIR_VEC)}, got {value!r}')
    return value


def _validate_finite_positive(value: Any, label: str) -> float:
    if isinstance(value, bool) or not isinstance(value, (int, float)) or not math.isfinite(value):
        raise ValueError(f'{label} must be a finite number')
    fv = float(value)
    if fv <= 0.0:
        raise ValueError(f'{label} must be positive')
    return fv


def room_box(
    mesh: Mesh,
    _x: float,
    _z: float,
    x0: float,
    x1: float,
    y0: float,
    y1: float,
    z0: float,
    z1: float,
    top_mat: str,
    side_mat: str,
) -> None:
    """Emit one watertight axis-aligned textured box into mesh."""
    if x1 - x0 <= 1e-6 or y1 - y0 <= 1e-6 or z1 - z0 <= 1e-6:
        return
    u0, u1 = x0 / REPEAT, x1 / REPEAT
    v0, v1 = z0 / REPEAT, z1 / REPEAT
    yv0, yv1 = y0 / REPEAT, y1 / REPEAT

    # Top (+Y)
    mesh.quad(
        top_mat,
        (0.0, 1.0, 0.0),
        ((x0, y1, z0), (u0, v0)),
        ((x1, y1, z0), (u1, v0)),
        ((x1, y1, z1), (u1, v1)),
        ((x0, y1, z1), (u0, v1)),
    )
    # Bottom (-Y)
    mesh.quad(
        side_mat,
        (0.0, -1.0, 0.0),
        ((x0, y0, z0), (u0, v0)),
        ((x0, y0, z1), (u0, v1)),
        ((x1, y0, z1), (u1, v1)),
        ((x1, y0, z0), (u1, v0)),
    )
    # -X face
    mesh.quad(
        side_mat,
        (-1.0, 0.0, 0.0),
        ((x0, y0, z0), (yv0, v0)),
        ((x0, y1, z0), (yv1, v0)),
        ((x0, y1, z1), (yv1, v1)),
        ((x0, y0, z1), (yv0, v1)),
    )
    # +X face
    mesh.quad(
        side_mat,
        (1.0, 0.0, 0.0),
        ((x1, y0, z0), (yv0, v0)),
        ((x1, y0, z1), (yv0, v1)),
        ((x1, y1, z1), (yv1, v1)),
        ((x1, y1, z0), (yv1, v0)),
    )
    # -Z face
    mesh.quad(
        side_mat,
        (0.0, 0.0, -1.0),
        ((x0, y0, z0), (yv0, u0)),
        ((x1, y0, z0), (yv0, u1)),
        ((x1, y1, z0), (yv1, u1)),
        ((x0, y1, z0), (yv1, u0)),
    )
    # +Z face
    mesh.quad(
        side_mat,
        (0.0, 0.0, 1.0),
        ((x0, y0, z1), (yv0, u0)),
        ((x0, y1, z1), (yv1, u0)),
        ((x1, y1, z1), (yv1, u1)),
        ((x1, y0, z1), (yv0, u1)),
    )


def _stopper_bounds(
    x0: float, x1: float, y: float, z0: float, z1: float, side: str
) -> tuple[float, float, float, float, float, float]:
    sy0, sy1 = y + STOPPER_Y_BOTTOM, y + STOPPER_Y_TOP
    if side == '+x':
        return (x1 - STOPPER_THICKNESS, x1, sy0, sy1, z0, z1)
    if side == '-x':
        return (x0, x0 + STOPPER_THICKNESS, sy0, sy1, z0, z1)
    if side == '+z':
        return (x0, x1, sy0, sy1, z1 - STOPPER_THICKNESS, z1)
    return (x0, x1, sy0, sy1, z0, z0 + STOPPER_THICKNESS)


def _shortest_tile_path(
    start_id: str,
    goal_id: str,
    adj: dict[str, list[str]],
) -> list[str] | None:
    if start_id == goal_id:
        return [start_id]
    q: deque[list[str]] = deque([[start_id]])
    seen = {start_id}
    while q:
        path = q.popleft()
        cur = path[-1]
        for nxt in adj.get(cur, ()):
            if nxt == goal_id:
                return path + [nxt]
            if nxt not in seen:
                seen.add(nxt)
                q.append(path + [nxt])
    return None


def lay_room(layout, sector_index: int, part, piece: dict, track) -> None:
    """Lay a Phase 1A hybrid grid room connected via route.ports.Port."""
    spec = piece.get('room')
    if not isinstance(spec, dict):
        raise ValueError('room must be a JSON object')
    allowed_keys = {
        'tile_size',
        'wall_thickness',
        'wall_height',
        'entry_tile',
        'exit_tile',
        'exit_dir',
        'tiles',
        'links',
        'boxes',
        'stoppers',
    }
    unknown = set(spec) - allowed_keys
    if unknown:
        raise ValueError(f'unknown room fields: {", ".join(sorted(unknown))}')
    if piece.get('elements'):
        raise ValueError('declare room objects in room.boxes rather than piece.elements')

    tile_size = _validate_finite_positive(spec.get('tile_size', DEFAULT_TILE_SIZE), 'room.tile_size')
    wall_t = _validate_finite_positive(spec.get('wall_thickness', WALL_THICKNESS), 'room.wall_thickness')
    wall_h = _validate_finite_positive(spec.get('wall_height', WALL_HEIGHT), 'room.wall_height')
    if tile_size < NARROW:
        raise ValueError(f'room.tile_size ({tile_size}) must be at least {NARROW}')
    if tile_size - 2.0 * wall_t <= 4.5:
        raise ValueError(
            f'room interior clear width ({tile_size - 2.0 * wall_t:.2f}) must exceed 4.5 for boxes'
        )

    origin = getattr(piece, 'origin', None)
    room_id = origin.entity_id if origin is not None else f'sector/{sector_index}/room/{len(layout.rooms) + 1}'

    # --- 1. Validate and connect incoming Port (reuse route/ports.py contract) ---
    d_in = cardinal(track.d)
    if d_in is None:
        raise ValueError('room requires a cardinal incoming heading (+x, -x, +z, -z)')
    in_dir_name = VEC_DIR[d_in]

    before = ports.incoming(layout, track)
    after = ports.entry(piece, track, Section('floor'), owner=room_id, slope=0.0)
    if before.section.kind == 'floor':
        after = replace(after, distance=before.distance)
    connection = ports.connect(before, after, grid=True)
    if track.run is not None:
        raise ValueError('room connects to a narrow floor road or floor port, not a rail')
    if track.free_port is None:
        if track.floor not in ('road', 'turn', 'module', 'trafo') or track.width != NARROW:
            raise ValueError('room must leave a narrow road or matching standard floor port')
        layout.open(layout.floors, track.p, d_in)
    layout.connections.append(connection)

    # --- 2. Validate tiles, links, stoppers, boxes ---
    raw_tiles = spec.get('tiles')
    if not isinstance(raw_tiles, list) or not raw_tiles:
        raise ValueError('room.tiles must be a non-empty list')
    tiles_by_id: dict[str, dict[str, Any]] = {}
    coords_used: set[tuple[int, int]] = set()
    stopper_records: list[dict[str, Any]] = []
    seen_stopper_ids: set[str] = set()

    for idx, rt in enumerate(raw_tiles):
        if not isinstance(rt, dict):
            raise ValueError(f'room.tiles[{idx}] must be an object')
        unknown_t = set(rt) - {'id', 'gx', 'gz', 'stopper_sides', 'top_mat'}
        if unknown_t:
            raise ValueError(f'room.tiles[{idx}] has unknown fields: {sorted(unknown_t)}')
        tid = _validate_id(rt.get('id'), f'room.tiles[{idx}].id')
        if tid in tiles_by_id:
            raise ValueError(f'duplicate room tile id: {tid!r}')
        gx, gz = rt.get('gx'), rt.get('gz')
        if type(gx) is not int or type(gz) is not int:
            raise ValueError(f'room.tiles[{idx}] gx and gz must be integers')
        if (gx, gz) in coords_used:
            raise ValueError(f'duplicate room tile coordinates ({gx}, {gz})')
        coords_used.add((gx, gz))
        shorthand_sides = rt.get('stopper_sides', [])
        if not isinstance(shorthand_sides, list):
            raise ValueError(f'room.tiles[{idx}].stopper_sides must be a list')
        tile_stoppers: set[str] = set()
        for side in shorthand_sides:
            sname = _validate_dir(side, f'room.tiles[{idx}].stopper_sides')
            if sname not in tile_stoppers:
                tile_stoppers.add(sname)
                local_sid = f'{tid}:{sname}'
                seen_stopper_ids.add(local_sid)
                stopper_records.append(
                    {
                        'entity_id': f'{room_id}/stopper/{local_sid}',
                        'local_id': local_sid,
                        'tile': tid,
                        'side': sname,
                    }
                )
        tiles_by_id[tid] = {
            'local_id': tid,
            'entity_id': f'{room_id}/tile/{tid}',
            'gx': gx,
            'gz': gz,
            'top_mat': str(rt.get('top_mat', 'Floor_Top_Boderless')),
            'open_sides': set(),
            'portal_sides': set(),
            'stopper_sides': tile_stoppers,
        }

    entry_tile_id = _validate_id(spec.get('entry_tile'), 'room.entry_tile')
    exit_tile_id = _validate_id(spec.get('exit_tile'), 'room.exit_tile')
    if entry_tile_id not in tiles_by_id:
        raise ValueError(f'room.entry_tile {entry_tile_id!r} not found in room.tiles')
    if exit_tile_id not in tiles_by_id:
        raise ValueError(f'room.exit_tile {exit_tile_id!r} not found in room.tiles')
    exit_dir_name = _validate_dir(spec.get('exit_dir', in_dir_name), 'room.exit_dir')
    exit_d = DIR_VEC[exit_dir_name]

    # Explicit stoppers with stable author IDs (recommended when flipping stopper side).
    raw_stoppers = spec.get('stoppers', [])
    if not isinstance(raw_stoppers, list):
        raise ValueError('room.stoppers must be a list')
    for idx, rs in enumerate(raw_stoppers):
        if not isinstance(rs, dict) or set(rs) - {'id', 'tile', 'side'}:
            raise ValueError(f'room.stoppers[{idx}] accepts only id, tile, side')
        sid = _validate_id(rs.get('id'), f'room.stoppers[{idx}].id')
        if sid in seen_stopper_ids:
            raise ValueError(f'duplicate room stopper id: {sid!r}')
        tid = _validate_id(rs.get('tile'), f'room.stoppers[{idx}].tile')
        if tid not in tiles_by_id:
            raise ValueError(f'room.stoppers[{idx}] references unknown tile {tid!r}')
        sname = _validate_dir(rs.get('side'), f'room.stoppers[{idx}].side')
        seen_stopper_ids.add(sid)
        tiles_by_id[tid]['stopper_sides'].add(sname)
        stopper_records.append(
            {
                'entity_id': f'{room_id}/stopper/{sid}',
                'local_id': sid,
                'tile': tid,
                'side': sname,
            }
        )

    # Links between adjacent tiles.
    raw_links = spec.get('links', [])
    if not isinstance(raw_links, list):
        raise ValueError('room.links must be a list')
    compiled_links: list[dict[str, Any]] = []
    seen_link_ids: set[str] = set()
    adj_dir: dict[tuple[str, str], tuple[str, dict[str, Any]]] = {}
    adj_graph: dict[str, list[str]] = {tid: [] for tid in tiles_by_id}

    for idx, rl in enumerate(raw_links):
        if not isinstance(rl, dict) or set(rl) - {'id', 'u', 'v', 'dir', 'kind'}:
            raise ValueError(f'room.links[{idx}] accepts only id, u, v, dir, kind')
        u = _validate_id(rl.get('u'), f'room.links[{idx}].u')
        v = _validate_id(rl.get('v'), f'room.links[{idx}].v')
        if u not in tiles_by_id or v not in tiles_by_id:
            raise ValueError(f'room.links[{idx}] references unknown tile ({u!r}, {v!r})')
        dname = _validate_dir(rl.get('dir'), f'room.links[{idx}].dir')
        lkind = rl.get('kind', 'push_opening')
        if lkind not in ('open', 'push_opening'):
            raise ValueError(f'room.links[{idx}].kind must be open or push_opening, got {lkind!r}')
        tu, tv = tiles_by_id[u], tiles_by_id[v]
        dx, dz = DIR_VEC[dname]
        if (tv['gx'] - tu['gx'], tv['gz'] - tu['gz']) != (dx, dz):
            raise ValueError(
                f'room.links[{idx}] ({u} -> {v} dir={dname}) does not match grid coordinates '
                f'({tu["gx"]},{tu["gz"]}) -> ({tv["gx"]},{tv["gz"]})'
            )
        local_lid = _validate_id(rl.get('id', f'{u}_to_{v}'), f'room.links[{idx}].id')
        if local_lid in seen_link_ids:
            raise ValueError(f'duplicate room link id: {local_lid!r}')
        seen_link_ids.add(local_lid)
        if (u, dname) in adj_dir or (v, OPP_DIR[dname]) in adj_dir:
            raise ValueError(f'duplicate link on edge ({u}, {dname}) <-> ({v}, {OPP_DIR[dname]})')
        link_rec = {
            'entity_id': f'{room_id}/link/{local_lid}',
            'local_id': local_lid,
            'u': u,
            'v': v,
            'dir': dname,
            'kind': lkind,
        }
        compiled_links.append(link_rec)
        adj_dir[(u, dname)] = (v, link_rec)
        adj_dir[(v, OPP_DIR[dname])] = (u, link_rec)
        adj_graph[u].append(v)
        adj_graph[v].append(u)
        tu['open_sides'].add(dname)
        tv['open_sides'].add(OPP_DIR[dname])

    # Verify entry_tile can actually reach exit_tile through authored open links before emitting geometry.
    tile_path = _shortest_tile_path(entry_tile_id, exit_tile_id, adj_graph)
    if tile_path is None:
        raise ValueError(
            f'room {room_id}: exit_tile {exit_tile_id!r} is unreachable from '
            f'entry_tile {entry_tile_id!r} via room.links'
        )

    # Boxes placed inside room tiles.
    raw_boxes = spec.get('boxes', [])
    if not isinstance(raw_boxes, list):
        raise ValueError('room.boxes must be a list')
    seen_box_ids: set[str] = set()
    box_tiles_used: set[str] = set()
    box_specs: list[tuple[str, str]] = []
    for idx, rb in enumerate(raw_boxes):
        if not isinstance(rb, dict) or set(rb) - {'id', 'tile'}:
            raise ValueError(f'room.boxes[{idx}] accepts only id, tile')
        bid = _validate_id(rb.get('id'), f'room.boxes[{idx}].id')
        if bid in seen_box_ids:
            raise ValueError(f'duplicate room box id: {bid!r}')
        btile = _validate_id(rb.get('tile'), f'room.boxes[{idx}].tile')
        if btile not in tiles_by_id:
            raise ValueError(f'room.boxes[{idx}] references unknown tile {btile!r}')
        if btile in box_tiles_used:
            raise ValueError(f'multiple boxes start on the same tile {btile!r}')
        seen_box_ids.add(bid)
        box_tiles_used.add(btile)
        box_specs.append((bid, btile))

    # Open entry and exit portal sides (with 5-wide portal mouth cheek jambs).
    entry_side = OPP_DIR[in_dir_name]
    tiles_by_id[entry_tile_id]['open_sides'].add(entry_side)
    tiles_by_id[entry_tile_id]['portal_sides'].add(entry_side)
    tiles_by_id[exit_tile_id]['open_sides'].add(exit_dir_name)
    tiles_by_id[exit_tile_id]['portal_sides'].add(exit_dir_name)

    # --- 3. Compute world coordinates & emit geometry ---
    edge = track.h + RISE
    hs = tile_size / 2.0
    entry_face = at(track.p, d_in, FUNNEL)
    entry_center = at(entry_face, d_in, hs)
    entry_gx = tiles_by_id[entry_tile_id]['gx']
    entry_gz = tiles_by_id[entry_tile_id]['gz']

    # Entry funnel: transitions standard V-road at track.p -> flat room floor at entry_face.
    part.extras.append((funnel, entry_face, back_of(d_in), edge, None))

    for tid, t in tiles_by_id.items():
        cx = entry_center[0] + (t['gx'] - entry_gx) * tile_size
        cz = entry_center[1] + (t['gz'] - entry_gz) * tile_size
        cy = edge
        x0, x1 = cx - hs, cx + hs
        z0, z1 = cz - hs, cz + hs
        t['center'] = [cx, cy, cz]
        t['bounds'] = [x0, x1, cy - FLOOR_DEPTH, cy, z0, z1]

        # Floor slab goes into part.extras -> split_sector_floors() -> Shadow-safe chunks!
        part.extras.append(
            (room_box, (cx, cz), x0, x1, cy - FLOOR_DEPTH, cy, z0, z1, t['top_mat'], 'Floor_Side')
        )

        # Solid masonry walls on closed sides (disjoint at corners: +-x own full [z0,z1], +-z inset).
        has_nx = '-x' not in t['open_sides']
        has_px = '+x' not in t['open_sides']
        x_in0 = x0 + (wall_t if has_nx else 0.0)
        x_in1 = x1 - (wall_t if has_px else 0.0)

        for dname in ('+x', '-x', '+z', '-z'):
            if dname not in t['open_sides']:
                if dname == '+x':
                    part.wall_extras.append(
                        (room_box, (cx, cz), x1 - wall_t, x1, cy, cy + wall_h, z0, z1, 'Floor_Top_Flat', 'Floor_Side')
                    )
                elif dname == '-x':
                    part.wall_extras.append(
                        (room_box, (cx, cz), x0, x0 + wall_t, cy, cy + wall_h, z0, z1, 'Floor_Top_Flat', 'Floor_Side')
                    )
                elif dname == '+z':
                    part.wall_extras.append(
                        (room_box, (cx, cz), x_in0, x_in1, cy, cy + wall_h, z1 - wall_t, z1, 'Floor_Top_Flat', 'Floor_Side')
                    )
                else:
                    part.wall_extras.append(
                        (room_box, (cx, cz), x_in0, x_in1, cy, cy + wall_h, z0, z0 + wall_t, 'Floor_Top_Flat', 'Floor_Side')
                    )
            elif dname in t['portal_sides'] and tile_size > NARROW + 1e-4:
                # Cheek jambs flanking the 5-wide funnel portal mouth so the ball cannot roll off the side ledge.
                half_mouth = NARROW / 2.0
                if dname == '+x':
                    part.wall_extras.append(
                        (room_box, (cx, cz), x1 - wall_t, x1, cy, cy + wall_h, z0, cz - half_mouth, 'Floor_Top_Flat', 'Floor_Side')
                    )
                    part.wall_extras.append(
                        (room_box, (cx, cz), x1 - wall_t, x1, cy, cy + wall_h, cz + half_mouth, z1, 'Floor_Top_Flat', 'Floor_Side')
                    )
                elif dname == '-x':
                    part.wall_extras.append(
                        (room_box, (cx, cz), x0, x0 + wall_t, cy, cy + wall_h, z0, cz - half_mouth, 'Floor_Top_Flat', 'Floor_Side')
                    )
                    part.wall_extras.append(
                        (room_box, (cx, cz), x0, x0 + wall_t, cy, cy + wall_h, cz + half_mouth, z1, 'Floor_Top_Flat', 'Floor_Side')
                    )
                elif dname == '+z':
                    part.wall_extras.append(
                        (room_box, (cx, cz), x_in0, cx - half_mouth, cy, cy + wall_h, z1 - wall_t, z1, 'Floor_Top_Flat', 'Floor_Side')
                    )
                    part.wall_extras.append(
                        (room_box, (cx, cz), cx + half_mouth, x_in1, cy, cy + wall_h, z1 - wall_t, z1, 'Floor_Top_Flat', 'Floor_Side')
                    )
                else:
                    part.wall_extras.append(
                        (room_box, (cx, cz), x_in0, cx - half_mouth, cy, cy + wall_h, z0, z0 + wall_t, 'Floor_Top_Flat', 'Floor_Side')
                    )
                    part.wall_extras.append(
                        (room_box, (cx, cz), cx + half_mouth, x_in1, cy, cy + wall_h, z0, z0 + wall_t, 'Floor_Top_Flat', 'Floor_Side')
                    )

    # Emit physical Phys_FloorStopper slabs (deduplicated per (tile, side), tagged with exact owner entity IDs).
    stoppers_by_edge_records: dict[tuple[str, str], list[dict[str, Any]]] = {}
    for srec in stopper_records:
        tid, sname = srec['tile'], srec['side']
        t = tiles_by_id[tid]
        x0, x1, _y0, cy, z0, z1 = t['bounds']
        sx0, sx1, sy0, sy1, sz0, sz1 = _stopper_bounds(x0, x1, cy, z0, z1, sname)
        srec['bounds'] = [sx0, sx1, sy0, sy1, sz0, sz1]
        stoppers_by_edge_records.setdefault((tid, sname), []).append(srec)

    for (tid, sname), recs in stoppers_by_edge_records.items():
        t = tiles_by_id[tid]
        sx0, sx1, sy0, sy1, sz0, sz1 = recs[0]['bounds']
        owner_ids = sorted(r['entity_id'] for r in recs)
        part.stopper_extras.append(
            (
                owner_ids,
                (
                    room_box,
                    (t['center'][0], t['center'][2]),
                    sx0,
                    sx1,
                    sy0,
                    sy1,
                    sz0,
                    sz1,
                    'Floor_Stopper_Wood',
                    'Floor_Stopper_Wood',
                ),
            )
        )

    # Place native P_Box elements and remember exact entry object identities for native manifest binding.
    compiled_boxes: list[dict[str, Any]] = []
    for bid, btile in box_specs:
        t = tiles_by_id[btile]
        pos = [t['center'][0], t['center'][1] + ELEMENT_LIFT['P_Box'], t['center'][2]]
        elem_entry = ('P_Box', sector_index, pos)
        layout.elements.append(elem_entry)
        compiled_boxes.append(
            {
                'entity_id': f'{room_id}/box/{bid}',
                'local_id': bid,
                'start_tile': btile,
                'spawn_position': list(pos),
                '_entry_key': id(elem_entry),
            }
        )

    # --- 4. Emit exit funnel, update route points, and publish standard exit Port ---
    exit_tile = tiles_by_id[exit_tile_id]
    exit_face = at((exit_tile['center'][0], exit_tile['center'][2]), exit_d, hs)
    exit_p = at(exit_face, exit_d, FUNNEL)
    part.extras.append((funnel, exit_face, exit_d, edge, None))

    layout.points.append(list(entry_face))
    for tid in tile_path:
        tc = tiles_by_id[tid]['center']
        layout.points.append([tc[0], tc[2]])
    layout.points.append(list(exit_face))
    layout.points.append(list(exit_p))

    span = FUNNEL + max(1, len(tile_path)) * tile_size + FUNNEL
    exit_port = Port(
        room_id,
        'exit',
        (exit_p[0], edge - RISE, exit_p[1]),
        exit_d,
        Section('floor'),
        origin,
        distance=after.distance + span,
        slope=0.0,
        smooth=False,
    )
    track.p = exit_p
    track.d = exit_d
    track.h = edge - RISE
    track.width = NARROW
    track.floor = 'road'
    track.slope = 0.0
    track.free_port = exit_port

    # --- 5. Compile exact push-rule graph from the SAME stopper table ---
    stoppers_by_edge: dict[tuple[str, str], list[str]] = {}
    for srec in stopper_records:
        stoppers_by_edge.setdefault((srec['tile'], srec['side']), []).append(srec['entity_id'])

    legal_pushes: list[dict[str, Any]] = []
    blocked_pushes: list[dict[str, Any]] = []
    for box_tid in sorted(tiles_by_id):
        for dname in ('+x', '-x', '+z', '-z'):
            opp = OPP_DIR[dname]
            back_edge = adj_dir.get((box_tid, opp))
            fwd_edge = adj_dir.get((box_tid, dname))
            if back_edge is None or fwd_edge is None:
                continue
            stand_tid, _ = back_edge
            dest_tid, fwd_link = fwd_edge
            # A stopper on (box_tid, dname) or (dest_tid, opp) physically blocks a box from crossing box_tid -> dest_tid.
            # A stopper on (box_tid, opp) or (stand_tid, dname) does NOT block pushing box_tid -> dest_tid because
            # the player ball passes straight through Phys_FloorStopper!
            blockers = sorted(
                set(stoppers_by_edge.get((box_tid, dname), ()))
                | set(stoppers_by_edge.get((dest_tid, opp), ()))
            )
            rule = {
                'stand_tile': stand_tid,
                'from_tile': box_tid,
                'to_tile': dest_tid,
                'dir': dname,
                'link_id': fwd_link['entity_id'],
            }
            if blockers:
                blocked_pushes.append({**rule, 'blocked_by': blockers})
            else:
                legal_pushes.append(rule)

    player_edges = [
        {
            'from_tile': lk['u'],
            'to_tile': lk['v'],
            'dir': lk['dir'],
            'link_id': lk['entity_id'],
        }
        for lk in compiled_links
    ] + [
        {
            'from_tile': lk['v'],
            'to_tile': lk['u'],
            'dir': OPP_DIR[lk['dir']],
            'link_id': lk['entity_id'],
        }
        for lk in compiled_links
    ]

    layout.rooms.append(
        {
            'entity_id': room_id,
            'sector': sector_index,
            'tile_size': tile_size,
            'entry_tile': entry_tile_id,
            'exit_tile': exit_tile_id,
            'entry_dir': in_dir_name,
            'exit_dir': exit_dir_name,
            'ports': {
                'entry': after.data(),
                'exit': exit_port.data(),
            },
            'tiles': [
                {
                    'entity_id': t['entity_id'],
                    'local_id': t['local_id'],
                    'gx': t['gx'],
                    'gz': t['gz'],
                    'center': t['center'],
                    'bounds': t['bounds'],
                    'open_sides': sorted(t['open_sides']),
                    'stopper_sides': sorted(t['stopper_sides']),
                }
                for t in tiles_by_id.values()
            ],
            'links': compiled_links,
            'stoppers': stopper_records,
            'boxes': compiled_boxes,
            'player_edges': player_edges,
            'legal_box_pushes': legal_pushes,
            'blocked_box_pushes': blocked_pushes,
        }
    )


def compile_gameplay_semantics(layout, manifest: dict[str, Any]) -> dict[str, Any]:
    """Bind authored room gameplay semantics to exact native manifest object names."""
    native_stopper_names: dict[tuple[int, str], str] = getattr(layout, 'native_stopper_names', {})
    native_elem_names: dict[int, str] = getattr(layout, 'native_element_names', {})
    rooms_out: list[dict[str, Any]] = []
    for room in getattr(layout, 'rooms', ()):
        sec = int(room['sector'])
        sector_obj = layout.sectors[sec - 1]
        chunk_owners: dict[str, list[str]] = getattr(sector_obj, 'stopper_chunk_owners', {})
        stopper_to_native: dict[str, list[str]] = {}
        for obj_name, owner_ids in chunk_owners.items():
            native_name = native_stopper_names.get((sec, obj_name))
            if native_name is None:
                continue
            for oid in owner_ids:
                stopper_to_native.setdefault(oid, []).append(native_name)

        bound_stoppers = [
            {
                'entity_id': s['entity_id'],
                'local_id': s['local_id'],
                'tile': s['tile'],
                'side': s['side'],
                'bounds': s['bounds'],
                'native_objects': sorted(set(stopper_to_native.get(s['entity_id'], ()))),
            }
            for s in room['stoppers']
        ]
        bound_boxes = [
            {
                'entity_id': b['entity_id'],
                'local_id': b['local_id'],
                'start_tile': b['start_tile'],
                'spawn_position': b['spawn_position'],
                'native_name': native_elem_names.get(b['_entry_key']),
            }
            for b in room['boxes']
        ]
        rooms_out.append(
            {
                'entity_id': room['entity_id'],
                'sector': sec,
                'tile_size': room['tile_size'],
                'entry_tile': room['entry_tile'],
                'exit_tile': room['exit_tile'],
                'entry_dir': room['entry_dir'],
                'exit_dir': room['exit_dir'],
                'ports': room['ports'],
                'tiles': room['tiles'],
                'links': room['links'],
                'stoppers': bound_stoppers,
                'boxes': bound_boxes,
                'player_edges': room['player_edges'],
                'legal_box_pushes': room['legal_box_pushes'],
                'blocked_box_pushes': room['blocked_box_pushes'],
            }
        )

    checkpoints_out = [
        {
            'entity_id': f'sector/{idx}/end',
            'sector_before': idx,
            'sector_after': idx + 1,
            'native_name': f'PC_TwoFlames_{idx:02d}',
            'position': list(marker),
        }
        for idx, (marker, _d) in enumerate(layout.checkpoints, start=1)
    ]

    return {
        'schema_version': 1,
        'role': 'build_and_verify_only',
        'runtime_dependency': False,
        'checkpoints': checkpoints_out,
        'rooms': rooms_out,
    }


def solve_room_semantics(
    semantics: dict[str, Any],
    *,
    room_id: str,
    goal_box_id: str,
    goal_tile: str,
    start_tile: str | None = None,
) -> dict[str, Any]:
    """Symbolic BFS solver consuming gameplay_semantics.json directly (never triangles)."""
    room = next((r for r in semantics.get('rooms', ()) if r['entity_id'] == room_id), None)
    if room is None:
        raise ValueError(f'room {room_id!r} not found in gameplay_semantics')

    p0 = start_tile or room['entry_tile']
    boxes_init = tuple(sorted((b['entity_id'], b['start_tile']) for b in room['boxes']))
    if not any(bid == goal_box_id for bid, _ in boxes_init):
        raise ValueError(f'box {goal_box_id!r} not found in room {room_id!r}')

    move_adj: dict[str, list[dict[str, str]]] = {}
    for edge in room['player_edges']:
        move_adj.setdefault(edge['from_tile'], []).append(edge)

    push_by_stand: dict[tuple[str, str], list[dict[str, str]]] = {}
    for rule in room['legal_box_pushes']:
        push_by_stand.setdefault((rule['stand_tile'], rule['from_tile']), []).append(rule)

    start_state = (p0, boxes_init)
    if dict(boxes_init)[goal_box_id] == goal_tile:
        return {
            'solvable': True,
            'min_steps': 0,
            'path': [],
            'legal_box_pushes': room['legal_box_pushes'],
            'blocked_box_pushes': room['blocked_box_pushes'],
        }

    q: deque[tuple[tuple[str, tuple[tuple[str, str], ...]], list[dict[str, Any]]]] = deque(
        [(start_state, [])]
    )
    visited = {start_state}

    while q:
        (player, boxes), path = q.popleft()
        box_map = dict(boxes)
        occupied = {tile: bid for bid, tile in boxes}

        # 1. Player walks along open edges to unoccupied tiles.
        for edge in move_adj.get(player, ()):
            nxt = edge['to_tile']
            if nxt in occupied:
                continue
            ns = (nxt, boxes)
            if ns not in visited:
                visited.add(ns)
                q.append(
                    (
                        ns,
                        path
                        + [
                            {
                                'action': 'move',
                                'from': player,
                                'to': nxt,
                                'dir': edge['dir'],
                                'link_id': edge['link_id'],
                            }
                        ],
                    )
                )

        # 2. Player pushes an adjacent box along a compiled legal push rule.
        for occ_tile, bid in occupied.items():
            for rule in push_by_stand.get((player, occ_tile), ()):
                dest = rule['to_tile']
                if dest in occupied:
                    continue
                new_box_map = dict(box_map)
                new_box_map[bid] = dest
                new_boxes = tuple(sorted(new_box_map.items()))
                step = {
                    'action': 'push',
                    'box_id': bid,
                    'stand': player,
                    'from': occ_tile,
                    'to': dest,
                    'dir': rule['dir'],
                    'link_id': rule['link_id'],
                }
                if new_box_map[goal_box_id] == goal_tile:
                    return {
                        'solvable': True,
                        'min_steps': len(path) + 1,
                        'path': path + [step],
                        'legal_box_pushes': room['legal_box_pushes'],
                        'blocked_box_pushes': room['blocked_box_pushes'],
                    }
                ns = (occ_tile, new_boxes)
                if ns not in visited:
                    visited.add(ns)
                    q.append((ns, path + [step]))

    return {
        'solvable': False,
        'min_steps': None,
        'path': [],
        'legal_box_pushes': room['legal_box_pushes'],
        'blocked_box_pushes': room['blocked_box_pushes'],
    }
