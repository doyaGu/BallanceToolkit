"""Parts of a laid-out level in one another's way.

The builder keeps one grid's floors apart; everything else meets here.  Each
piece of the route (ballance.route.layout.Part) takes up boxes: its floors,
pieces off the grid, cut floors, rails, elements, pads and balloon, as they
stand.  The room the ball rolls through is CLASH_HEADROOM above the floors
a piece lays and CLASH_RAIL_ROOM above its rails' middles, and the room its
elements move in is what they take up.  A piece's boxes in that room over
another piece's floors are in the ball's way, unless one goes on from the
other (or a branch comes back to it), or only rails and falls come between
them (a rail's end over the area it drops into, a log reaching back under
the rail it is dropped onto from)."""

from __future__ import annotations

import math
from pathlib import Path

from ..core.obj import Box, Mesh
from ..game.measures import (
    BALL_RADIUS,
    CLASH_HEADROOM,
    CLASH_OVERLAP,
    CLASH_RAIL_ROOM,
    CLASH_RAIL_STEP,
)
from ..kit.floors import CELL, RISE, WALL
from ..kit.railings import RADIUS, centre_line
from .assets import Assets
from .ir.specs import PIECE_CATALOG
from .layout import Layout, Part
from .modules import MODULE_FLOORS

# Pieces the ball flies along, not rolling on a floor.
FLOWN = PIECE_CATALOG.flown_kinds
# Elements the ball passes through or that are not in its way, and the
# sacks, which swing into it on purpose (over a road, or under a beam's crest
# into the beam crossing below).
PASSED = ('P_Extra_Point', 'P_Extra_Life', 'P_Trafo_', 'P_Modul_26')


def _bounds(points: list[tuple[float, float, float]]) -> Box | None:
    if not points:
        return None
    return (
        min(p[0] for p in points),
        max(p[0] for p in points),
        min(p[1] for p in points),
        max(p[1] for p in points),
        min(p[2] for p in points),
        max(p[2] for p in points),
    )


def placed_box(path: Path, position: list[float], turn: float) -> Box | None:
    """The bounds of an OBJ placed and turned as the manifest places it."""
    px, py, pz = position
    t = math.radians(turn)
    c, s = math.cos(t), math.sin(t)
    points = []
    for line in path.read_text(encoding='utf-8').splitlines():
        if line.startswith('v '):
            x, y, z = (float(v) for v in line.split()[1:4])
            points.append((px + x * c + z * s, py + y, pz - x * s + z * c))
    return _bounds(points)


# how far above its road's top a part without physics may reach and still lie flush
FLUSH = 0.05


def _room(box: Box, top: float | None = None) -> Box:
    """The room above a floor whose top is at top (the box's, unless given)."""
    x0, x1, y0, y1, z0, z1 = box
    return (x0, x1, y0, (y1 if top is None else top) + CLASH_HEADROOM, z0, z1)


def part_boxes(part: Part, assets: Assets) -> tuple[list[Box], list[Box]]:
    """What a part takes up, and the room the ball rolls through on it."""
    solid: list[Box] = []
    room: list[Box] = []
    for grid, piece in part.floors:
        # a cell's width at a time along a sloping road
        i0, j0, i1, j1 = piece.rect
        if piece.y0 == piece.y1:
            strips = [(i0, j0, i1, j1)]
        elif piece.axis == 0:
            strips = [(i, j0, i + 1, j1) for i in range(i0, i1)]
        else:
            strips = [(i0, j, i1, j + 1) for j in range(j0, j1)]
        for a0, b0, a1, b1 in strips:
            heights = [piece.height(i, j) for i in (a0, a1) for j in (b0, b1)]
            low, high = min(heights), max(heights)
            box = (
                grid.ox + a0 * CELL,
                grid.ox + a1 * CELL,
                low - WALL,
                high + RISE,
                grid.oz + b0 * CELL,
                grid.oz + b1 * CELL,
            )
            solid.append(box)
            room.append(_room((box[0], box[1], low, high + RISE, box[4], box[5])))
    floor_top = max((box[3] for box in solid), default=None)
    for function, (x, z), *rest in part.extras:
        mesh = Mesh()
        function(mesh, x, z, *rest)
        box = _bounds(
            [
                tuple(float(v) for v in line.split()[1:4])
                for line in mesh.lines
                if line.startswith('v ')
            ]
        )
        if box:
            solid.append(box)
            room.append(_room(box))
    for function, (x, z), *rest in getattr(part, 'wall_extras', ()):
        mesh = Mesh()
        function(mesh, x, z, *rest)
        box = _bounds(
            [
                tuple(float(v) for v in line.split()[1:4])
                for line in mesh.lines
                if line.startswith('v ')
            ]
        )
        if box:
            # Room masonry walls are solid obstacles (checked against other parts' headroom),
            # not walkable floor surfaces themselves.
            solid.append(box)
    for kind, _, position, turn in part.module_floors:
        for floor in MODULE_FLOORS[kind]:
            if floor.support:
                continue  # independently placed and checked by scenery.fit
            box = placed_box(assets.out / assets.mesh(floor.name), position, turn)
            if not box:
                continue
            if any(group.startswith('Phys_') for group in floor.groups):
                solid.append(box)
                room.append(_room(box))
            elif floor_top is None or box[3] > floor_top + FLUSH:
                # a clamp, cap or pillar has no physics: nothing rolls on it,
                # and a railing's clamp, flush with its road, is in no one's way
                solid.append(box)
    for entry in part.elements + part.modules:
        kind, _, position, *turn = entry
        pose = part.mechanism_entries.get(id(entry))
        if pose:
            position, turn = pose['position'], [pose['yaw']]
        if not kind.startswith(PASSED):
            box = placed_box(assets.out / assets.mesh(kind), position, turn[0] if turn else 0.0)
            if box:
                # what moves needs its room too: a drawbridge's plank stands
                # 9.6 up before it falls
                solid.append(box)
                room.append(box)
    for kind, position, turn in part.marks:
        box = placed_box(assets.out / assets.mesh(kind), position, turn)
        if box:
            solid.append(box)
            room.append(_room(box))
    for path in part.railings:
        line = centre_line(path)
        for a, b in zip(line, line[1:]):
            solid.append(
                (
                    min(a[0], b[0]) - RADIUS,
                    max(a[0], b[0]) + RADIUS,
                    min(a[1], b[1]) - RADIUS,
                    max(a[1], b[1]) + RADIUS,
                    min(a[2], b[2]) - RADIUS,
                    max(a[2], b[2]) + RADIUS,
                )
            )
    rails, clearance = rail_boxes(part.segments)
    solid.extend(rails)
    room.extend(clearance)
    return solid, room


def rail_boxes(segments):
    """Rail solids and the swept space of a ball above each segment."""
    solid, room = [], []
    for a, b in segments:
        reach = max(a.gauge / 2 + a.radius, b.gauge / 2 + b.radius)
        bank_height = max(abs(math.sin(math.radians(r.bank))) * r.gauge / 2 for r in (a, b))
        tube = max(a.radius, b.radius)
        # a sloping rail a few units at a time
        steps = max(1, math.ceil(math.dist((a.x, a.z), (b.x, b.z)) / CLASH_RAIL_STEP))
        for k in range(steps):
            p, q = (
                [a.x + (b.x - a.x) * t, a.y + (b.y - a.y) * t, a.z + (b.z - a.z) * t]
                for t in (k / steps, (k + 1) / steps)
            )
            # the tubes reach across the rail, not along it
            rx = reach if abs(b.z - a.z) > 1e-6 else tube
            rz = reach if abs(b.x - a.x) > 1e-6 else tube
            box = (
                min(p[0], q[0]) - rx,
                max(p[0], q[0]) + rx,
                min(p[1], q[1]) - tube - bank_height,
                max(p[1], q[1]) + tube + bank_height,
                min(p[2], q[2]) - rz,
                max(p[2], q[2]) + rz,
            )
            solid.append(box)
            beam = a.gauge == b.gauge == 0
            # On a single beam the ball sits on the tube, rather than
            # between two tubes. Its top reaches radius + diameter above
            # the centre, and its sides extend beyond the thin beam.
            clearance = (
                max(CLASH_RAIL_ROOM, tube + 2 * BALL_RADIUS + 0.15) if beam else CLASH_RAIL_ROOM
            )
            # The ball overhangs a tube along the track as well as across
            # it, including at an endpoint entering the next piece.
            room_x, room_z = max(rx, BALL_RADIUS), max(rz, BALL_RADIUS)
            room.append(
                (
                    min(p[0], q[0]) - room_x,
                    max(p[0], q[0]) + room_x,
                    box[2],
                    max(p[1], q[1]) + bank_height + clearance,
                    min(p[2], q[2]) - room_z,
                    max(p[2], q[2]) + room_z,
                )
            )
    return solid, room


def _overlap(a: Box, b: Box) -> float:
    """How far two boxes overlap, across (the lesser of X and Z) if they
    overlap up and down too, else 0."""
    dx = min(a[1], b[1]) - max(a[0], b[0])
    dy = min(a[3], b[3]) - max(a[2], b[2])
    dz = min(a[5], b[5]) - max(a[4], b[4])
    return min(dx, dz) if dy > 0 and dx > 0 and dz > 0 else 0.0


def _name(part: Part) -> str:
    if part.branch:
        return (
            f"sector {part.sector}'s piece {part.branch} ({part.what}) of the branch off "
            f'piece {part.index}'
        )
    if part.index:
        return f"sector {part.sector}'s piece {part.index} ({part.what})"
    return f"sector {part.sector}'s {part.what}"


def _before_map(parts: list[Part]) -> dict[int, list[int]]:
    before: dict[int, list[int]] = {}
    for part in parts:
        if part.after is not None:
            before.setdefault(part.step, []).append(part.after)
        if part.joins is not None:
            before.setdefault(part.joins, []).append(part.step)
    return before


def _neighbours(
    parts: list[Part], a: Part, b: Part, before: dict[int, list[int]] | None = None
) -> bool:
    """Whether one part goes on from the other (or a branch comes back to
    it) with only rails and falls between them."""
    if a is b:
        return True
    if before is None:
        before = _before_map(parts)
    for later, earlier in ((a, b), (b, a)):
        steps = list(before.get(later.step, []))
        seen: set[int] = set()
        while steps:
            step = steps.pop()
            if step == earlier.step:
                return True
            if step in seen:
                continue
            seen.add(step)
            if parts[step].what in FLOWN:
                steps += before.get(step, [])
    return False


def _extra_box(extra: tuple) -> Box | None:
    function, (x, z), *rest = extra
    mesh = Mesh()
    function(mesh, x, z, *rest)
    return _bounds(
        [
            tuple(float(v) for v in line.split()[1:4])
            for line in mesh.lines
            if line.startswith('v ')
        ]
    )


def _floor_piece_boxes(grid, piece) -> tuple[list[Box], list[Box]]:
    solid: list[Box] = []
    room: list[Box] = []
    i0, j0, i1, j1 = piece.rect
    if piece.y0 == piece.y1:
        strips = [(i0, j0, i1, j1)]
    elif piece.axis == 0:
        strips = [(i, j0, i + 1, j1) for i in range(i0, i1)]
    else:
        strips = [(i0, j, i1, j + 1) for j in range(j0, j1)]
    for a0, b0, a1, b1 in strips:
        heights = [piece.height(i, j) for i in (a0, a1) for j in (b0, b1)]
        low, high = min(heights), max(heights)
        box = (
            grid.ox + a0 * CELL,
            grid.ox + a1 * CELL,
            low - WALL,
            high + RISE,
            grid.oz + b0 * CELL,
            grid.oz + b1 * CELL,
        )
        solid.append(box)
        room.append(_room((box[0], box[1], low, high + RISE, box[4], box[5])))
    return solid, room


def _self_clashes(part: Part, scoped_grid_exemptions: set[tuple[int, int]]) -> list[str]:
    """Detect vertical self-intersections inside a single Part:
      1. Multi-turn swept floor paths / helices (non-adjacent sweep extras).
      2. Multi-turn swept rail paths / rail helices (non-adjacent rail segments).
      3. Multi-grid Parts (e.g. stacked switchback legs) outside scoped grid exemptions.
    """
    found: list[str] = []

    # 1. Swept floor extras (floor_path / floor helix) — check only sequential sweep
    #    slices so triangulated flat floor_polygon faces never false-positive.
    sweep_extras = [e for e in part.extras if getattr(e[0], '__name__', '') == 'sweep']
    if len(sweep_extras) >= 8:
        extra_boxes: list[tuple[Box, Box, float]] = []
        cum_dist = 0.0
        prev_c: tuple[float, float, float] | None = None
        for extra in sweep_extras:
            box = _extra_box(extra)
            if box is None:
                continue
            cx = (box[0] + box[1]) / 2.0
            cy = (box[2] + box[3]) / 2.0
            cz = (box[4] + box[5]) / 2.0
            if prev_c is not None:
                cum_dist += math.dist(prev_c, (cx, cy, cz))
            prev_c = (cx, cy, cz)
            extra_boxes.append((box, _room(box), cum_dist))
        hit_pos: tuple[float, float] | None = None
        for i in range(len(extra_boxes)):
            si, ri, di = extra_boxes[i]
            for j in range(i + 6, len(extra_boxes)):
                sj, rj, dj = extra_boxes[j]
                if dj - di < 12.0:
                    continue
                if _overlap(si, rj) > CLASH_OVERLAP or _overlap(sj, ri) > CLASH_OVERLAP:
                    a, b = (si, rj) if _overlap(si, rj) > CLASH_OVERLAP else (sj, ri)
                    hit_pos = (
                        (max(a[0], b[0]) + min(a[1], b[1])) / 2.0,
                        (max(a[4], b[4]) + min(a[5], b[5])) / 2.0,
                    )
                    break
            if hit_pos is not None:
                break
        if hit_pos is not None:
            found.append(
                f"{_name(part)} self-intersects vertically along its own path, near "
                f'({hit_pos[0]:.0f}, {hit_pos[1]:.0f})'
            )

    # 2. Swept rail segments (rail_path / rail helix) — skip flat native beam_turn hairpins
    if part.what in PIECE_CATALOG.self_clash_curve_kinds and len(part.segments) >= 8:
        seg_boxes: list[tuple[list[Box], list[Box], float]] = []
        cum_dist = 0.0
        for a_ring, b_ring in part.segments:
            s_list, r_list = rail_boxes([(a_ring, b_ring)])
            cum_dist += math.dist((a_ring.x, a_ring.y, a_ring.z), (b_ring.x, b_ring.y, b_ring.z))
            seg_boxes.append((s_list, r_list, cum_dist))
        hit_pos = None
        for i in range(len(seg_boxes)):
            si_list, ri_list, di = seg_boxes[i]
            for j in range(i + 6, len(seg_boxes)):
                sj_list, rj_list, dj = seg_boxes[j]
                if dj - di < 12.0:
                    continue
                for sa in si_list:
                    for rb in rj_list:
                        if _overlap(sa, rb) > CLASH_OVERLAP:
                            hit_pos = (
                                (max(sa[0], rb[0]) + min(sa[1], rb[1])) / 2.0,
                                (max(sa[4], rb[4]) + min(sa[5], rb[5])) / 2.0,
                            )
                            break
                    if hit_pos is not None:
                        break
                if hit_pos is not None:
                    break
                for sb in sj_list:
                    for ra in ri_list:
                        if _overlap(sb, ra) > CLASH_OVERLAP:
                            hit_pos = (
                                (max(sb[0], ra[0]) + min(sb[1], ra[1])) / 2.0,
                                (max(sb[4], ra[4]) + min(sb[5], ra[5])) / 2.0,
                            )
                            break
                    if hit_pos is not None:
                        break
                if hit_pos is not None:
                    break
            if hit_pos is not None:
                break
        if hit_pos is not None:
            found.append(
                f"{_name(part)} self-intersects vertically along its own rail, near "
                f'({hit_pos[0]:.0f}, {hit_pos[1]:.0f})'
            )

    # 3. Distinct Floors grids inside one Part (e.g. switchback stacked legs)
    by_grid: dict[int, tuple[list[Box], list[Box]]] = {}
    for grid, piece in part.floors:
        gid = id(grid)
        s_list, r_list = _floor_piece_boxes(grid, piece)
        slot = by_grid.setdefault(gid, ([], []))
        slot[0].extend(s_list)
        slot[1].extend(r_list)
    gids = list(by_grid)
    if len(gids) >= 2:
        for ia in range(len(gids)):
            for ib in range(ia + 1, len(gids)):
                ga, gb = gids[ia], gids[ib]
                if (ga, gb) in scoped_grid_exemptions:
                    continue
                sa_list, ra_list = by_grid[ga]
                sb_list, rb_list = by_grid[gb]
                hit = None
                for sa in sa_list:
                    for rb in rb_list:
                        if _overlap(sa, rb) > CLASH_OVERLAP:
                            hit = (sa, rb)
                            break
                    if hit is not None:
                        break
                if hit is None:
                    for sb in sb_list:
                        for ra in ra_list:
                            if _overlap(sb, ra) > CLASH_OVERLAP:
                                hit = (sb, ra)
                                break
                        if hit is not None:
                            break
                if hit is not None:
                    a, b = hit
                    x = (max(a[0], b[0]) + min(a[1], b[1])) / 2.0
                    z = (max(a[4], b[4]) + min(a[5], b[5])) / 2.0
                    found.append(
                        f"{_name(part)} self-intersects across stacked decks, near ({x:.0f}, {z:.0f})"
                    )
                    return found
    return found


def _drop_corridor_clashes(
    layout: Layout,
    part_solids: list[tuple[Part, list[Box], list[Box]]],
) -> list[str]:
    """Check scoped drop_shaft flight corridors against ALL solids (excluding only
    the drop_shaft's own release lip and lower landing floor). Any roof, wall, or
    neighboring slab intruding into the flight corridor is reported."""
    found: list[str] = []
    drop_corridors = [
        c for c in getattr(layout, 'vertical_corridors', ()) if c.get('kind') == 'drop_shaft'
    ]
    if not drop_corridors:
        return found
    for corr in drop_corridors:
        owner = corr.get('owner')
        rel = corr['release_pos']
        land = corr['landing_center']
        # Tight open flight column strictly between lower landing top (+0.25) and upper release top (+headroom).
        cx = (rel[0] + land[0]) / 2.0
        cz = (rel[2] + land[2]) / 2.0
        # Flight cylinder around the drop trajectory from just past release lip to landing center.
        x0 = min(rel[0], land[0]) - BALL_RADIUS
        x1 = max(rel[0], land[0]) + BALL_RADIUS
        z0 = min(rel[2], land[2]) - BALL_RADIUS
        z1 = max(rel[2], land[2]) + BALL_RADIUS
        flight_box: Box = (
            x0,
            x1,
            float(land[1]) + 0.5,
            float(rel[1]) - 0.5,
            z0,
            z1,
        )
        if flight_box[3] <= flight_box[2]:
            continue
        for part, solid, _ in part_solids:
            pid = part.origin.entity_id if part.origin else None
            if pid == owner:
                # Only exempt the drop_shaft's own lip and landing floors (already in scoped_grid_exemptions);
                # still check any wall_extras/blocks added to the same part!
                check_solids = [
                    box
                    for fn, (x, z), *rest in getattr(part, 'wall_extras', ())
                    for box in [_extra_box((fn, (x, z), *rest))]
                    if box is not None
                ]
            else:
                check_solids = solid
            for sbox in check_solids:
                if _overlap(sbox, flight_box) > CLASH_OVERLAP:
                    hx = (max(sbox[0], flight_box[0]) + min(sbox[1], flight_box[1])) / 2.0
                    hz = (max(sbox[4], flight_box[4]) + min(sbox[5], flight_box[5])) / 2.0
                    found.append(
                        f"{_name(part)} intrudes into drop_shaft {owner!r} flight corridor, near "
                        f'({hx:.0f}, {hz:.0f})'
                    )
                    break
    return found


def clashes(layout: Layout, assets: Assets) -> list[str]:
    """What is in the ball's way, one line for each pair of pieces."""
    boxes = [(part, *part_boxes(part, assets)) for part in layout.parts]
    before = _before_map(layout.parts)
    scoped_exempt = getattr(layout, 'scoped_grid_exemptions', set())
    found = []
    for part, _, _ in boxes:
        found.extend(_self_clashes(part, scoped_exempt))
    for part, solid, _ in boxes:
        for other, _, room in boxes:
            if _neighbours(layout.parts, part, other, before):
                continue
            hits = [(a, b) for a in solid for b in room if _overlap(a, b) > CLASH_OVERLAP]
            if hits:
                a, b = hits[0]
                x = (max(a[0], b[0]) + min(a[1], b[1])) / 2
                z = (max(a[4], b[4]) + min(a[5], b[5])) / 2
                found.append(
                    f"{_name(part)} is in the ball's way over {_name(other)}, near "
                    f'({x:.0f}, {z:.0f})'
                )
    found.extend(_drop_corridor_clashes(layout, boxes))
    return found
